/**
 * @file        cs700h.c
 * @author      Bruce Dearing
 * @date        22/04/2026
 * @version     1.1
 * @brief       Simulates a CS700H Tipping Bucket Rain Gauge using a Raspberry Pi 5.
 *
 * @details     The program emulates the reed switch behavior of a physical gauge
 *              by generating momentary pulses on a GPIO pin, one pulse per bucket tip.
 *
 *              Rainfall is modelled as a bucket that fills continuously. The bucket tips (one
 *              pulse) each time 0.254 mm of rain has accumulated. Any partial fill is kept
 *              when the rainfall rate changes, including across dry periods, so the total
 *              number of tips always matches the total rain described by the data file.
 *
 * @par Logic
 *              Uses a dual-thread architecture:
 *              - Reader Thread: Parses the weather data file (mm/hr, duration in seconds) and
 *                calculates the time the bucket takes to fill at that rate.
 *              - Sender Thread: Adds up the rain that has fallen, and executes GPIO toggling
 *                using libgpiod, utilizing nanosecond-base absolute timing to prevent clock drift.
 *
 * @par Data file
 *              One weather block per line, as "mm_per_hour,duration_seconds", i.e. "30,60" is
 *              30 mm/hr of rain for 60 seconds. A rate of 0 is a dry period. The file is read
 *              again from the top when its end is reached.
 *
 * @par Hardware
 *              Raspberry Pi 5 (using /dev/gpiochip4, later /dev/gpiochip15)
 *              Default BCM Pin: 17 (Physical Pin 11)
 *
 * @par Wiring
 *              This setup simulates the closure of the CS700.
 * @verbatim
 *              GPIO_OUT_PIN (BCM 17) ───┐
 *                                       │ [Optoisolator / NPN MOSFET]
 *                                      GND ─────────────────────┘
 * @endverbatim
 *
 * @par Sensor Specs
 *              - Resolution: 0.254 mm (0.01 inch) per tip.
 *              - Pulse Width: 50 ms (emulating reed switch closure).
 *              - Timing: Nanosecond precision via CLOCK_MONOTONIC.
 *
 * @par Usage
 *              `./cs700h <file_path> [gpio_chip] [gpio_pin]` @n
 *              Example: `./cs700h rain_data.txt /dev/gpiochip4 17`
 *
 * @par Build
 *              Requires libgpiod v2 and pthread. (Handled by the supplied make file.) @n
 *              `gcc -o cs700h cs700h.c -lgpiod -lpthread`
 *
 * @par Mods
 *              18/12/2026 - Replaced the per-block pulse scheduling with a bucket-fill model.
 *              The old code tipped at the start of every rain block, and let the previous block's
 *              schedule carry into the next one, so tip counts were wrong whenever the tip interval
 *              was not a neat fraction of the block length. Reader block times are now measured from
 *              the previous block's end, so they can't drift. Comments converted to Doxygen.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <pthread.h>
#include <signal.h>
#include <time.h>
#include <ctype.h>
#include <poll.h>
#include <gpiod.h>
#include "console_utils.h"
#include "file_utils.h"

/**
 * @defgroup cs700h_config Configuration constants
 * @brief    Compile-time settings for the emulated gauge and the program's limits.
 * @{
 */
#define MAX_LINE_LENGTH 1024                  /**< Longest line expected in the data file. */
#define CPU_WAIT_USEC 10000                   /**< Short sleep, in microseconds, to avoid busy loops (unused). */

#define GPIO_CHIP		"/dev/gpiochip15"     /**< Default GPIO chip. Pi 4 and earlier gpiochip0, Pi 5 used gpiochip4 until Sep 2026, it now uses gpiochip15. */
#define GPIO_PIN    	17                    /**< Default BCM pin 17, physical pin 11. */
#define MM_PER_TIP      0.254                 /**< CS700H: 0.254 mm of rain per tip. */
#define PULSE_WIDTH_NS  50000000LL            /**< Reed switch closure duration, in nanoseconds (50 ms). */

#define NS_PER_SEC 1000000000LL               /**< Nanoseconds in one second. */
#define NS_PER_MS  1000000LL                  /**< Nanoseconds in one millisecond. */
#define SEC_PER_HOUR 3600                     /**< Seconds in one hour. */
#define DEADLINE_GUARD_NS 1000LL              /**< 1 us added to timed waits so the wake-up lands just after the bucket is full, not just before it. */
/** @} */

/** @brief Define to turn on the DEBUG_PRINT() messages. Comment this line out to disable all debug prints. */
#define DEBUG_MODE

#ifdef DEBUG_MODE
    /** @brief Prints a "DEBUG: " prefixed printf-style message to stdout. Becomes empty space during compilation when #DEBUG_MODE is not defined. */
    #define DEBUG_PRINT(fmt, ...) printf("DEBUG: " fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(fmt, ...)
#endif

/**
 * @defgroup cs700h_gpio GPIO handles
 * @brief    The libgpiod objects used to drive the output pin.
 * @{
 */
/** @brief The open GPIO chip. */
struct gpiod_chip *chip = NULL;
#ifdef GPIOD_V2
    /** @brief libgpiod v2 line settings, freed once the line has been requested. */
    struct gpiod_line_settings *settings = NULL;
    /** @brief libgpiod v2 line configuration, freed once the line has been requested. */
    struct gpiod_line_config   *line_cfg = NULL;
    /** @brief libgpiod v2 line request, the handle used to set the pin. */
    struct gpiod_line_request  *request  = NULL;
#else
    /** @brief libgpiod v1 uses a single line handle. */
    struct gpiod_line *gpio_line = NULL;
#endif
/** @brief The GPIO line (BCM pin) number driven by the program. */
unsigned int offset = GPIO_PIN;
/** @brief Return code from requesting the GPIO line. */
int req_ret;
/** @} */

/** @brief Global pointer to the open data file. */
FILE *file_ptr = NULL;
/** @brief Path to the data file, from the command line. */
char *file_path = NULL;

/** @brief Set to true when the program should shut down. Every thread loop checks it. */
atomic_bool terminate = false;

/** @brief The program's name (argv[0]), used in console error messages. */
const char *program_name = "unknown";

/**
 * @brief Nanoseconds the bucket takes to fill (one tip) at the current rainfall rate, 0 means dry.
 * @details Written by reader_thread(), read by sender_thread(). Protected by #pulse_sleep_mutex.
 */
long long shared_interval_ns = 0;

/** @brief Protects #file_ptr, so only one thread reads the data file at a time. */
static pthread_mutex_t file_mutex = PTHREAD_MUTEX_INITIALIZER;
/** @brief Protects #shared_interval_ns, and is the mutex #pulse_sleep_cond waits on. */
static pthread_mutex_t pulse_sleep_mutex = PTHREAD_MUTEX_INITIALIZER;
/** @brief Wakes sender_thread() early when the rate changes, or on shutdown. Initialized in main() to use CLOCK_MONOTONIC. */
static pthread_cond_t  pulse_sleep_cond;
/** @brief Mutex for #reader_sleep_cond. */
pthread_mutex_t reader_sleep_mutex = PTHREAD_MUTEX_INITIALIZER;
/** @brief Wakes reader_thread() early on shutdown. Initialized in main() to use CLOCK_MONOTONIC. */
pthread_cond_t  reader_sleep_cond;

/** @brief Handle of the reader thread, see reader_thread(). */
pthread_t read_thread;
/** @brief Handle of the sender thread, see sender_thread(). */
pthread_t send_thread;
/** @brief Handle of the signal handling thread, see signal_thread(). */
pthread_t sig_thread;

/** @brief True once read_thread has been created, so cleanup knows to join it. */
bool read_thread_created = false;
/** @brief True once send_thread has been created, so cleanup knows to join it. */
bool send_thread_created = false;
/** @brief True once sig_thread has been created, so cleanup knows to join it. */
bool sig_thread_created = false;

/** @brief True once #pulse_sleep_cond has been initialized. */
bool pulse_cond_init = false;
/** @brief True once #reader_sleep_cond has been initialized. */
bool reader_cond_init = false;

/**
 * @brief Cleans up everything the program allocated, and exits.
 *
 * @details Sets #terminate, wakes both worker threads, joins the threads, destroys the
 *          mutexes and condition variables, releases the GPIO line, closes the data file
 *          and exits. Safe to call at any point of start-up, it only releases what exists.
 *
 * @param[in] exit_code The exit code to send on close.
 *
 * @note Does not return.
 */
void cleanup_and_exit(int exit_code) {
    atomic_store(&terminate, true);
    // Wake sender
    pthread_mutex_lock(&pulse_sleep_mutex);
    if (pulse_cond_init) pthread_cond_broadcast(&pulse_sleep_cond);
    pthread_mutex_unlock(&pulse_sleep_mutex);

    // Wake reader
    pthread_mutex_lock(&reader_sleep_mutex);
    if (reader_cond_init) pthread_cond_signal(&reader_sleep_cond);
    pthread_mutex_unlock(&reader_sleep_mutex);

    if (read_thread_created) {
        pthread_join(read_thread, NULL);
        read_thread_created = false;
    }

    if (send_thread_created) {
        pthread_join(send_thread, NULL);
        send_thread_created = false;
    }

    if (sig_thread_created) {
        pthread_cancel(sig_thread);
        pthread_join(sig_thread, NULL);
        sig_thread_created = false;
    }

    pthread_mutex_destroy(&pulse_sleep_mutex);
    pthread_mutex_destroy(&reader_sleep_mutex);
    pthread_mutex_destroy(&file_mutex);
    if (pulse_cond_init) pthread_cond_destroy(&pulse_sleep_cond);
    if (reader_cond_init) pthread_cond_destroy(&reader_sleep_cond);

    // Close resources
    if (file_ptr) fclose(file_ptr);

#ifdef GPIOD_V2
    if (request != NULL) {
        gpiod_line_request_release(request);
        request = NULL;
    }
    if (line_cfg != NULL) {
        gpiod_line_config_free(line_cfg);
        line_cfg = NULL;
    }
    if (settings) {
        gpiod_line_settings_free(settings);
        settings = NULL;
    }
#else
    if (gpio_line) {
        gpiod_line_release(gpio_line);
        gpio_line = NULL;
    }
#endif
    if (chip) { gpiod_chip_close(chip); chip = NULL; }

    // Cleanup utilities
    console_cleanup();
    exit(exit_code);
}


// ---------------- Helpers ----------------

/**
 * @brief Sleeps for a number of nanoseconds, using nanosleep().
 *
 * @param[in] ns Nanoseconds to sleep.
 *
 * @pre ns is less than one second (the value goes straight into tv_nsec).
 */
static void sleep_ns(long long ns) {
    struct timespec ts = {.tv_nsec = ns};
    nanosleep(&ts, NULL);
}

/**
 * @brief Returns the time between two timespecs, in nanoseconds.
 *
 * @param[in] from The earlier time.
 * @param[in] to   The later time.
 *
 * @return `to` minus `from` in nanoseconds, negative if `to` is earlier.
 */
static long long timespec_diff_ns(const struct timespec *from, const struct timespec *to) {
    return (long long)(to->tv_sec - from->tv_sec) * NS_PER_SEC + (to->tv_nsec - from->tv_nsec);
}

/**
 * @brief Adds a number of nanoseconds to a timespec, keeping tv_nsec in range.
 *
 * @param[in,out] ts The time to move forward.
 * @param[in]     ns Nanoseconds to add.
 */
static void timespec_add_ns(struct timespec *ts, long long ns) {
    long long total = (long long)ts->tv_sec * NS_PER_SEC + ts->tv_nsec + ns;
    ts->tv_sec = (time_t)(total / NS_PER_SEC);
    ts->tv_nsec = (long)(total % NS_PER_SEC);
}

/**
 * @brief Drives the output pin high for #PULSE_WIDTH_NS, then low again.
 *
 * @details Driving the pin high turns on the ULN2803A channel. Its open collector output pulls
 *          the CR10000Xe P terminal low, then the pin returns low, simulating one reed
 *          switch closure (one bucket tip).
 *
 * @note Blocks the calling thread for the pulse width (50 ms).
 */
static void simulate_tip(void) {
#ifdef GPIOD_V2
    gpiod_line_request_set_value(request, offset, GPIOD_LINE_VALUE_ACTIVE);
    sleep_ns(PULSE_WIDTH_NS);
    gpiod_line_request_set_value(request, offset, GPIOD_LINE_VALUE_INACTIVE);
#else
    gpiod_line_set_value(gpio_line, 1);
    sleep_ns(PULSE_WIDTH_NS);
    gpiod_line_set_value(gpio_line, 0);
#endif
}



// ---------------- Threads ----------------

/**
 * @brief Dedicated signal handling thread.
 *
 * @details Waits for SIGINT, SIGTERM or SIGQUIT, sets #terminate, and wakes the reader and
 *          sender threads so they can see it and exit.
 *
 * @param[in] arg Unused.
 *
 * @return NULL.
 *
 * @note The signals are blocked in main() before any thread is created, so this thread is the
 *       only one that receives them. It runs in normal thread context, not a signal handler.
 */
void* signal_thread(void* arg) {
    (void)arg;
    int sig;
    sigset_t wait_set;
    sigemptyset(&wait_set);
    sigaddset(&wait_set, SIGINT);
    sigaddset(&wait_set, SIGTERM);
    sigaddset(&wait_set, SIGQUIT); // Ctrl+backslash

    sigwait(&wait_set, &sig);     // Blocks until a signal arrives

    atomic_store(&terminate, true);

    // safely wake threads
    pthread_mutex_lock(&pulse_sleep_mutex);
    pthread_cond_broadcast(&pulse_sleep_cond);
    pthread_mutex_unlock(&pulse_sleep_mutex);

    pthread_mutex_lock(&reader_sleep_mutex);
    pthread_cond_broadcast(&reader_sleep_cond);
    pthread_mutex_unlock(&reader_sleep_mutex);

    return NULL;
}


/**
 * @brief Reads the data file, and sets how fast the bucket fills for each weather block.
 *
 * @details For each line ("mm_per_hour,duration_seconds") it converts the rainfall rate into the
 *          time the bucket takes to fill, publishes that in #shared_interval_ns, wakes the
 *          sender, and then waits for the duration of the block.
 *
 *          Each block ends exactly `duration` after the previous block ended, instead of
 *          `duration` after the reader finished processing it, so the timing can't drift
 *          however many times the file is read through.
 *
 * @param[in] arg Unused.
 *
 * @return NULL.
 *
 * @post #shared_interval_ns holds the interval of the block being run, 0 for a dry block.
 *
 * @warning If the data file is empty or can't be read, this loop retries without any delay.
 *
 * @see sender_thread()
 */
void* reader_thread(void* arg) {
    (void) arg;
    char *line = NULL;
    double mm_per_hour = 0;
    unsigned long duration_sec = 0;
    struct timespec block_end; // When the current weather block ends.

    clock_gettime(CLOCK_MONOTONIC, &block_end);

    while (!atomic_load(&terminate)) {
        line = get_next_line_copy(file_ptr, &file_mutex);
        if (line) {
            char *saveptr; // Our place keeper in the string.
            char *token; // Where we temporarily store each token.
            if ((token = strtok_r(line, " ,", &saveptr))) mm_per_hour = (double)atof(token);
            if ((token = strtok_r(NULL, " ,", &saveptr))) duration_sec = (long) atol(token);

            free(line);
            line = NULL;

            long long new_interval_ns;

            if (mm_per_hour > 0) {
                // (Seconds per Hour * Nanoseconds per second) / (Target mm / mm per tip)
                double tips_per_hour = mm_per_hour / MM_PER_TIP;
                new_interval_ns = (long long)((SEC_PER_HOUR * NS_PER_SEC) / tips_per_hour);
            } else {
                new_interval_ns = 0; // Flag for "dry"
            }

            pthread_mutex_lock(&pulse_sleep_mutex);
            shared_interval_ns = new_interval_ns; // Change the shared interval.
            pthread_cond_broadcast(&pulse_sleep_cond); // Alert sender of change
            pthread_mutex_unlock(&pulse_sleep_mutex);

            // Wait for the duration of this weather block, measured from the end of the last one.
            timespec_add_ns(&block_end, (long long)duration_sec * NS_PER_SEC);

            pthread_mutex_lock(&reader_sleep_mutex);
            while (!atomic_load(&terminate)) {
                if (pthread_cond_timedwait(&reader_sleep_cond, &reader_sleep_mutex, &block_end) == ETIMEDOUT) break;
            }
            pthread_mutex_unlock(&reader_sleep_mutex);
        }
    }
    return NULL;
}


/**
 * @brief Models the bucket filling with rain, and pulses the GPIO pin each time it tips.
 *
 * @details Keeps a fill level between 0.0 (empty) and 1.0 (tips). Each time round the loop it
 *          adds the rain that fell since the last time, at the rate that applied during that
 *          time. When the level reaches 1.0 it pulses the pin once and takes 1.0 off, so any
 *          extra stays in the bucket for the next tip.
 *
 *          When it has nothing to do it sleeps until the bucket will be full at the current
 *          rate, and is woken early by reader_thread() if the rate changes. The fill level is
 *          kept through rate changes and through dry periods, just as the water stays in a
 *          real bucket.
 *
 * @param[in] arg Unused.
 *
 * @return NULL.
 *
 * @note The first tip happens after one full bucket of rain, not at the start of the first
 *       rain block, because the bucket starts empty.
 *
 * @see reader_thread()
 */
void* sender_thread(void* arg) {
    (void)arg;
    struct timespec last_update;  // The time rain was last added to the bucket.
    double fill = 0.0;            // How full the bucket is, 0.0 (empty) up to 1.0 (tips).
    long long interval_ns = 0;    // Nanoseconds per tip that 'fill' is currently rising at, 0 = dry.

    clock_gettime(CLOCK_MONOTONIC, &last_update);

    while (!atomic_load(&terminate)) {
        // Add the rain that fell since the last update, at the rate that applied during that time.
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (interval_ns > 0) {
            fill += (double)timespec_diff_ns(&last_update, &now) / (double)interval_ns;
        }
        last_update = now;

        if (fill >= 1.0) {
            simulate_tip(); // Pulse the pin
            fill -= 1.0;    // Anything over 1.0 stays in the bucket.
            continue;       // Go round again to add the rain that fell during the pulse.
        }

        pthread_mutex_lock(&pulse_sleep_mutex);
        if (shared_interval_ns != interval_ns) {
            // The reader changed the rate. 'fill' is already up to date, so the new rate applies from now.
            interval_ns = shared_interval_ns;
        } else if (interval_ns > 0) {
            // Raining: sleep until the bucket will be full at this rate. Timedwait wakes up at that time,
            // or earlier if the reader changes the rate.
            long long remaining_ns = (long long)((1.0 - fill) * (double)interval_ns) + DEADLINE_GUARD_NS;
            struct timespec deadline = now;
            timespec_add_ns(&deadline, remaining_ns);

            while (!atomic_load(&terminate) && shared_interval_ns == interval_ns) {
                if (pthread_cond_timedwait(&pulse_sleep_cond, &pulse_sleep_mutex, &deadline) == ETIMEDOUT) break;
            }
        } else {
            // Dry period: just wait for the reader to signal a change. 'fill' stays as it is.
            while (!atomic_load(&terminate) && shared_interval_ns == interval_ns) {
                pthread_cond_wait(&pulse_sleep_cond, &pulse_sleep_mutex);
            }
        }
        pthread_mutex_unlock(&pulse_sleep_mutex);
    }
    return NULL;
}


/**
 * @brief Program entry point. Opens the data file and the GPIO line, and starts the threads.
 *
 * @details Takes one to three arguments, and uses the defaults #GPIO_CHIP and #GPIO_PIN for any
 *          left out. To change the pin you must also give the chip.
 *          i.e. `cs700h <file_path> [gpio_chip] [gpio_pin]`
 *
 *          Creates the signal, reader and sender threads, then waits for the signal thread to
 *          finish (Ctrl-C), and cleans up.
 *
 * @param[in] argc Number of command line arguments.
 * @param[in] argv Command line arguments: argv[1] the path of the data file, argv[2] the GPIO
 *                 chip (i.e. /dev/gpiochip15), argv[3] the BCM pin number.
 *
 * @return 0 on success, 1 if the file or GPIO line can't be opened, or the usage is wrong.
 *         Failures after start-up exit through cleanup_and_exit().
 *
 * @note Errors are printed to stderr with safe_console_error().
 */
int main(int argc, char *argv[]) {

    if (argc < 2) {
        safe_console_error("Usage: %s <file_path> <GPIO_chip> <GPIO_pin>\n", argv[0]);
        return 1;
    }
    program_name = argv[0]; // Global variable to hold the program name for console errors.
    file_path = argv[1];

    file_ptr = fopen(file_path, "r");
    if (!file_ptr) {
        safe_console_error("Failed to open file: %s\n", strerror(errno));
        cleanup_and_exit(1);
    }
    //ternary statement to set GPIO_CHIP if supplied in args or the default
    const char *chip_path = (argc >= 3) ? argv[2] : GPIO_CHIP;

    // ternary statement to set GPIO_OUT_PIN if supplied in args or default
    offset = (argc >= 4) ? atoi(argv[3]) : GPIO_PIN;

    chip = gpiod_chip_open(chip_path);

    if (!chip) {
        perror("gpiod_chip_open");
        cleanup_and_exit(1);
    }

#ifdef GPIOD_V2
    settings = gpiod_line_settings_new();
    if (!settings) { perror("settings"); cleanup_and_exit(1); }
    gpiod_line_settings_set_active_low(settings, false); // Sets Active high to 3.3V
    gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(settings, GPIOD_LINE_VALUE_INACTIVE);

    line_cfg = gpiod_line_config_new();
    if (!line_cfg) { perror("line_cfg"); cleanup_and_exit(1); }

    req_ret = gpiod_line_config_add_line_settings(line_cfg, &offset, 1, settings);
    if (req_ret) { perror("add line settings"); cleanup_and_exit(1); }

    request = gpiod_chip_request_lines(chip, NULL, line_cfg);
    if (!request) { perror("request lines"); cleanup_and_exit(1); }
    gpiod_line_config_free(line_cfg); // Free this struct, as it are no longer needed.
    line_cfg = NULL;
    gpiod_line_settings_free(settings); // Free this struct, as it is no longer needed.
    settings = NULL;
#else
    gpio_line = gpiod_chip_get_line(chip, offset);
    if (!gpio_line) { perror("get line"); cleanup_and_exit(1); }

    req_ret = gpiod_line_request_output(gpio_line, "cs700h", 0); // 0 = initial low
    if (req_ret) { perror("request output"); cleanup_and_exit(1); }
#endif

    // Block signals in main (inherited by all threads)
    sigset_t block_set;
    sigemptyset(&block_set);
    sigaddset(&block_set, SIGINT);
    sigaddset(&block_set, SIGTERM);
    sigaddset(&block_set, SIGQUIT);
    pthread_sigmask(SIG_BLOCK, &block_set, NULL);

    // Initialize the pulse and reader conditions to use CLOCK_MONOTONIC
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&pulse_sleep_cond, &attr); // Initialize the global variable here
    pulse_cond_init = true;
    pthread_cond_init(&reader_sleep_cond, &attr); // Initialize the global variable here
    reader_cond_init = true;
    pthread_condattr_destroy(&attr);


    if (pthread_create(&sig_thread, NULL, signal_thread, NULL) != 0) {
        safe_console_error("Failed to create signal thread: %s\n", strerror(errno));
        atomic_store(&terminate, true); // <- symmetrical, but not required
        cleanup_and_exit(1);
    } else sig_thread_created = true;

    if (pthread_create(&read_thread, NULL, reader_thread, NULL) != 0) {
        safe_console_error("Failed to create reader thread: %s\n", strerror(errno));
        atomic_store(&terminate, true); // <- needed because sig_thread is running
        cleanup_and_exit(1);
    } else read_thread_created = true;

    if (pthread_create(&send_thread, NULL, sender_thread, NULL) != 0) {
        safe_console_error("Failed to create sender thread: %s\n", strerror(errno));
        atomic_store(&terminate, true); // <- needed because read_thread is running
        cleanup_and_exit(1);
    } else send_thread_created = true;

    safe_console_print("Press 'ctrl-c' to quit.\n");
    pthread_join(sig_thread, NULL);
    sig_thread_created = false; // Already joined, so cleanup_and_exit() must not cancel and join it again.
    safe_console_print("\rProgram %s terminated.\n", program_name);
    cleanup_and_exit(0);
    return 0; // We won't get here, but it quiets verbose warnings on a no return value.
}
