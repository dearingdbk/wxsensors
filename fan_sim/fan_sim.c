/**
 * @file        fan_sim.c
 * @author      Bruce Dearing
 * @date        21/12/2026
 * @version     1.1
 * @brief       Simulates a PC-style fan tachometer signal using a Raspberry Pi 5.
 *
 * The program emulates the open-collector tach pulses of a physical fan by generating momentary active pulses on a
 * GPIO pin, driving an NPN transistor that sinks the tach line (same shield topology used for the CS700H reed-switch
 * emulation).
 *
 * @par Threads
 *      - Sender thread: toggles the GPIO using libgpiod with nanosecond absolute timing to prevent clock drift. The
 *        pulse rate is derived from the current simulated RPM.
 *      - Input thread: puts the terminal into raw mode and polls stdin for Up/Down arrow keys, adjusting the RPM within
 *        [MIN_RPM, max_rpm] and redrawing a single, in-place status line.
 *      - Signal thread: waits for SIGINT, SIGTERM or SIGQUIT and starts an orderly shutdown.
 *
 * @par Hardware
 *      Raspberry Pi 5. The GPIO chip is given on the command line (/dev/gpiochip4 up to Sep 2026, /dev/gpiochip15 since,
 *      see GPIO_CHIP). Default BCM pin 27 (physical pin 13).
 *
 * @par Wiring
 *      GPIO_PIN (BCM 27) drives the base of an NPN transistor (ULN2803A channel); the collector sinks the tach line low
 *      for the pulse duration, mimicking an open-collector fan tach pulse (active = pulse present).
 *
 * @par Fan specs
 *      - Pulses per revolution: 2 (typical 3/4-wire PC fan tach, PULSES_PER_REV).
 *      - Pulse width: 200 us (must stay well under the pulse period at max RPM).
 *      - Timing: nanosecond precision via CLOCK_MONOTONIC.
 *      - Starting RPM: 3000. Adjustable in RPM_STEP increments between MIN_RPM and max_rpm (default MAX_RPM_DEFAULT,
 *        set by the third argument).
 *
 * @par Usage
 *      ./fan_sim \<gpio_chip\> [gpio_pin] [max_rpm] @n
 *      Example: ./fan_sim /dev/gpiochip15 17 6000 @n
 *      Controls: Up arrow = +RPM_STEP, Down arrow = -RPM_STEP, Ctrl+C = quit.
 *
 * @par Build
 *      Requires libgpiod and pthread (handled by the supplied makefile). @n
 *      gcc -o fan_sim fan_sim.c ../common/console_utils.c -I../include -lgpiod -lpthread
 *
 * @par Modification history
 *      - 21/12/2026: terminate is now an atomic_bool; the libgpiod v2 settings and line config were freed twice on exit;
 *        the signal thread was joined twice on exit; the pin and max RPM arguments are checked (atoi() turned text into 0);
 *        pthread_create() errors are reported from the return code; usage and file name corrected; Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <time.h>
#include <ctype.h>
#include <poll.h>
#include <gpiod.h>
#include "console_utils.h"

#define GPIO_CHIP           "/dev/gpiochip15"  ///< Documented default chip (Pi 4 and earlier gpiochip0, Pi 5 gpiochip4 until Sep 2026, now gpiochip15). Not used: the chip is a required argument.
#define GPIO_PIN            27                 ///< Default BCM pin 27, physical pin 13.

#define PULSES_PER_REV      2                  ///< Typical 3/4-wire PC fan tach output.
#define PULSE_WIDTH_NS      200000LL           ///< Active pulse width, 200 us.

#define DEFAULT_RPM         3000               ///< Starting RPM.
#define MIN_RPM             0                  ///< Floor, 0 means "stalled" (no pulses).
#define MAX_RPM_DEFAULT     6000               ///< Upper limit unless overridden via argv[3].
#define RPM_STEP            100                ///< RPM change per arrow keypress.

#define NS_PER_SEC          1000000000LL       ///< Nanoseconds in a second.
#define INPUT_POLL_MS        150               ///< How often input_thread rechecks terminate, in milliseconds.
#define ESC_SEQ_TIMEOUT_MS    50               ///< Wait for the rest of an escape sequence, in milliseconds.

#define DEBUG_MODE ///< Comment this line out to disable all debug prints.

/// @cond INTERNAL
#ifdef DEBUG_MODE
    #define DEBUG_PRINT(fmt, ...) printf("DEBUG: " fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(fmt, ...) // Becomes empty space during compilation
#endif
/// @endcond


struct gpiod_chip *chip = NULL;  ///< Open GPIO chip.
#ifdef GPIOD_V2
    struct gpiod_line_settings *settings = NULL;  ///< libgpiod v2 line settings, freed once the line is requested.
    struct gpiod_line_config   *line_cfg = NULL;  ///< libgpiod v2 line config, freed once the line is requested.
    struct gpiod_line_request  *request  = NULL;  ///< libgpiod v2 line request, used to set the pin.
#else
    struct gpiod_line *gpio_line = NULL;  ///< libgpiod v1 uses a single gpio_line handle.
#endif
unsigned int offset = GPIO_PIN;  ///< BCM pin driven.
int req_ret;                     ///< Return value of the libgpiod line requests.

/// Set to true to ask every thread to finish. Written by the signal thread and cleanup_and_exit().
atomic_bool terminate = false;

const char *program_name = "unknown";  ///< argv[0], used in console messages.

int current_rpm = DEFAULT_RPM;      ///< Current simulated RPM. Only ever written by input_thread.
int max_rpm = MAX_RPM_DEFAULT;      ///< Upper RPM limit. Set once in main() before threads start.
volatile long long shared_interval_ns = 0; ///< Nanoseconds between pulses, 0 == stalled/no pulses. Guarded by data_mutex.

static struct termios orig_termios;      ///< Terminal settings to restore on exit.
static bool termios_saved = false;       ///< orig_termios holds valid settings.

pthread_mutex_t data_mutex = PTHREAD_MUTEX_INITIALIZER;                    ///< Protects shared_interval_ns.
static pthread_mutex_t pulse_sleep_mutex = PTHREAD_MUTEX_INITIALIZER;      ///< Pairs with pulse_sleep_cond.
static pthread_cond_t  pulse_sleep_cond;  ///< Wakes the sender early. Initialised in main() against CLOCK_MONOTONIC.

pthread_t input_thread_id; ///< Input thread.
pthread_t send_thread;     ///< Sender thread.
pthread_t sig_thread;      ///< Signal thread.

bool input_thread_created = false; ///< input_thread_id needs joining.
bool send_thread_created = false;  ///< send_thread needs joining.
bool sig_thread_created = false;   ///< sig_thread needs joining.
bool pulse_cond_init = false;      ///< pulse_sleep_cond has been initialised.

/**
 * @brief Restores the terminal to its original (pre-raw-mode) settings.
 *
 * Does nothing if raw mode was never enabled.
 */
void restore_terminal(void) {
    if (termios_saved) {
        tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios);
        termios_saved = false;
    }
}

/**
 * @brief Stops the threads, releases the GPIO and the terminal, and exits the program.
 *
 * Sets @ref terminate, wakes the sender thread, joins the threads that were created, releases the GPIO line and chip,
 * restores the terminal, and calls exit().
 *
 * @param[in] exit_code Exit status passed to exit().
 * @note Safe to call from main() at any point during start-up; only the resources already created are released.
 */
void cleanup_and_exit(int exit_code) {
    // Wake sender. terminate is set under the mutex so the sender cannot miss it.
    pthread_mutex_lock(&pulse_sleep_mutex);
    atomic_store(&terminate, true);
    if (pulse_cond_init) pthread_cond_broadcast(&pulse_sleep_cond);
    pthread_mutex_unlock(&pulse_sleep_mutex);

    if (send_thread_created) {
        pthread_join(send_thread, NULL);
        send_thread_created = false;
    }

    if (input_thread_created) {
        pthread_join(input_thread_id, NULL); // input_thread polls with a timeout, so it will exit on its own
        input_thread_created = false;
    }

    if (sig_thread_created) {
        pthread_cancel(sig_thread);
        pthread_join(sig_thread, NULL);
        sig_thread_created = false;
    }

    pthread_mutex_destroy(&pulse_sleep_mutex);
    pthread_mutex_destroy(&data_mutex);
    if (pulse_cond_init) pthread_cond_destroy(&pulse_sleep_cond);

    // Close GPIO resources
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

    restore_terminal();
    printf("\n"); // Leave the status line intact and drop the shell prompt below it
    console_cleanup();
    exit(exit_code);
}


// ---------------- Helpers ----------------

/**
 * @brief Sleeps for a number of nanoseconds using nanosleep().
 *
 * @param[in] ns Nanoseconds to sleep, less than one second.
 */
static void sleep_ns(long long ns) {
    struct timespec ts = {.tv_nsec = ns};
    nanosleep(&ts, NULL);
}

/**
 * @brief Sends one fan tach pulse.
 *
 * Drives the output pin active for PULSE_WIDTH_NS, turning on the ULN2803A channel so its open collector output pulls
 * the CR1000X tach input low, then returns the pin inactive.
 */
static void simulate_pulse(void) {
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

/**
 * @brief Converts an RPM into the nanoseconds between tach pulses, using PULSES_PER_REV.
 *
 * @param[in] rpm Target RPM, 0 or less means stalled.
 * @return The interval in nanoseconds, or 0 if rpm is 0 or less (no pulses).
 */
static long long compute_interval_ns(int rpm) {
    if (rpm <= 0) return 0;
    double pulses_per_sec = ((double)rpm / 60.0) * PULSES_PER_REV;
    return (long long)(NS_PER_SEC / pulses_per_sec);
}

/**
 * @brief Redraws the one line RPM status display in place, without a newline.
 *
 * Uses a carriage return and the ANSI erase-to-end-of-line sequence, so the terminal must support them.
 *
 * @param[in] rpm The RPM to display.
 */
static void print_rpm(int rpm) {
    printf("\r\033[KFan RPM: %d  (Up/Down to adjust, range %d-%d, Ctrl+C to quit)",
           rpm, MIN_RPM, max_rpm);
    fflush(stdout);
}


// ---------------- Threads ----------------

/**
 * @brief Waits for SIGINT, SIGTERM or SIGQUIT and starts an orderly shutdown.
 *
 * Sets @ref terminate and wakes the sender thread so every thread can leave its loop and be joined.
 *
 * @param[in] arg Unused.
 * @return NULL.
 * @note The signals are blocked in main() before any thread is created, so sigwait() receives them.
 */
void* signal_thread(void* arg) {
    (void)arg;
    int sig;
    sigset_t wait_set;
    sigemptyset(&wait_set);
    sigaddset(&wait_set, SIGINT);
    sigaddset(&wait_set, SIGTERM);
    sigaddset(&wait_set, SIGQUIT);

    sigwait(&wait_set, &sig);     // Blocks until a signal arrives

    pthread_mutex_lock(&pulse_sleep_mutex);
    atomic_store(&terminate, true);
    pthread_cond_broadcast(&pulse_sleep_cond);
    pthread_mutex_unlock(&pulse_sleep_mutex);

    return NULL;
}

/**
 * @brief Emits fan tach pulses at the interval set by shared_interval_ns.
 *
 * Uses absolute CLOCK_MONOTONIC timing so the rate holds steady even as pulse handling jitters. When the interval is 0
 * (RPM at the floor) the thread sleeps until the input thread changes the RPM.
 *
 * @param[in] arg Unused.
 * @return NULL when @ref terminate is set.
 */
void* sender_thread(void* arg) {
    (void)arg;
    struct timespec next_pulse;
    clock_gettime(CLOCK_MONOTONIC, &next_pulse);

    while (!atomic_load(&terminate)) {
        long long current_interval_ns;

        pthread_mutex_lock(&data_mutex);
        current_interval_ns = shared_interval_ns;
        pthread_mutex_unlock(&data_mutex);

        if (current_interval_ns > 0) {
            simulate_pulse();

            long long next_ns = (long long)next_pulse.tv_sec * NS_PER_SEC + next_pulse.tv_nsec + current_interval_ns;
            next_pulse.tv_sec = (time_t)(next_ns / NS_PER_SEC);
            next_pulse.tv_nsec = (long)(next_ns % NS_PER_SEC);

            pthread_mutex_lock(&pulse_sleep_mutex);
            if (!atomic_load(&terminate)) {
                // Wakes exactly at next_pulse, OR immediately if the input
                // thread changes the RPM (broadcast), so a step-change takes
                // effect on the very next pulse rather than after a stale wait.
                pthread_cond_timedwait(&pulse_sleep_cond, &pulse_sleep_mutex, &next_pulse);
            }
            pthread_mutex_unlock(&pulse_sleep_mutex);
        } else {
            // Stalled: wait for the input thread to bring RPM above 0
            pthread_mutex_lock(&pulse_sleep_mutex);
            if (!atomic_load(&terminate)) pthread_cond_wait(&pulse_sleep_cond, &pulse_sleep_mutex);
            pthread_mutex_unlock(&pulse_sleep_mutex);
            // Reset reference clock so we don't burst out stale pulses
            clock_gettime(CLOCK_MONOTONIC, &next_pulse);
        }
    }
    return NULL;
}

/// A decoded key press.
typedef enum {
    KEY_NONE,   ///< Nothing usable was read.
    KEY_UP,     ///< Up arrow.
    KEY_DOWN,   ///< Down arrow.
    KEY_OTHER   ///< Any other key.
} arrow_key_t;

/**
 * @brief Reads one key event from stdin, decoding the ESC [ A and ESC [ B arrow key sequences.
 *
 * Call only after poll() reports stdin is readable, with the terminal in raw mode. A lone Esc times out waiting for
 * the rest of the sequence and is reported as KEY_OTHER.
 *
 * @return KEY_UP, KEY_DOWN, KEY_OTHER, or KEY_NONE if nothing usable was read.
 */
static arrow_key_t read_key(void) {
    unsigned char c;
    if (read(STDIN_FILENO, &c, 1) != 1) return KEY_NONE;

    if (c != 0x1B) return KEY_OTHER; // Not an escape sequence

    struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };
    unsigned char seq0, seq1;

    if (poll(&pfd, 1, ESC_SEQ_TIMEOUT_MS) <= 0) return KEY_OTHER; // Lone ESC
    if (read(STDIN_FILENO, &seq0, 1) != 1) return KEY_NONE;
    if (seq0 != '[') return KEY_OTHER;

    if (poll(&pfd, 1, ESC_SEQ_TIMEOUT_MS) <= 0) return KEY_OTHER;
    if (read(STDIN_FILENO, &seq1, 1) != 1) return KEY_NONE;

    if (seq1 == 'A') return KEY_UP;
    if (seq1 == 'B') return KEY_DOWN;
    return KEY_OTHER;
}

/**
 * @brief Reads the Up and Down arrow keys and adjusts the RPM.
 *
 * Each press changes current_rpm by RPM_STEP within MIN_RPM to max_rpm, passes the new interval to the sender thread,
 * wakes it, and redraws the status line. poll() uses a short timeout (INPUT_POLL_MS) so the thread notices
 * @ref terminate and can be joined promptly.
 *
 * @param[in] arg Unused.
 * @return NULL when @ref terminate is set.
 */
void* input_thread(void* arg) {
    (void)arg;
    struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };

    print_rpm(current_rpm); // Initial draw

    while (!atomic_load(&terminate)) {
        int ret = poll(&pfd, 1, INPUT_POLL_MS);
        if (ret <= 0 || !(pfd.revents & POLLIN)) continue; // Timeout: recheck terminate

        arrow_key_t key = read_key();
        if (key != KEY_UP && key != KEY_DOWN) continue;

        int new_rpm = current_rpm + (key == KEY_UP ? RPM_STEP : -RPM_STEP);
        if (new_rpm > max_rpm) new_rpm = max_rpm;
        if (new_rpm < MIN_RPM) new_rpm = MIN_RPM;

        if (new_rpm == current_rpm) continue; // Already at a bound

        current_rpm = new_rpm;
        long long new_interval = compute_interval_ns(current_rpm);

        pthread_mutex_lock(&data_mutex);
        shared_interval_ns = new_interval;
        pthread_mutex_unlock(&data_mutex);

        pthread_mutex_lock(&pulse_sleep_mutex);
        pthread_cond_broadcast(&pulse_sleep_cond); // Wake sender so the new rate applies immediately
        pthread_mutex_unlock(&pulse_sleep_mutex);

        print_rpm(current_rpm);
    }
    return NULL;
}


/**
 * @brief Puts stdin into raw mode, so arrow keys can be read without Enter or echo.
 *
 * Disables line buffering and echo. ISIG stays on so Ctrl+C and Ctrl+\\ still raise SIGINT and SIGQUIT for the signal thread.
 *
 * @retval 0  Raw mode enabled.
 * @retval -1 stdin is not a terminal, or the terminal settings could not be read or set.
 */
static int enable_raw_mode(void) {
    if (!isatty(STDIN_FILENO)) {
        safe_console_error("stdin is not a terminal; arrow-key input is unavailable.\n");
        return -1;
    }
    if (tcgetattr(STDIN_FILENO, &orig_termios) == -1) {
        safe_console_error("tcgetattr failed: %s\n", strerror(errno));
        return -1;
    }
    termios_saved = true;

    struct termios raw = orig_termios;
    raw.c_lflag &= ~(ICANON | ECHO); // No line buffering, no local echo. ISIG stays on.
    raw.c_cc[VMIN] = 0;              // Non-blocking-style reads...
    raw.c_cc[VTIME] = 0;             // ...paired with poll() in input_thread.

    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == -1) {
        safe_console_error("tcsetattr failed: %s\n", strerror(errno));
        termios_saved = false;
        return -1;
    }
    return 0;
}


/**
 * @brief Opens the GPIO line, starts the signal, sender and input threads, and waits for a signal.
 *
 * @param[in] argc Argument count.
 * @param[in] argv Arguments: @n
 *   gpio_chip - GPIO chip device path (required). @n
 *   gpio_pin - BCM pin offset, default GPIO_PIN. @n
 *   max_rpm - upper RPM bound, default MAX_RPM_DEFAULT.
 * @return 0 on a clean shutdown, 1 if an argument, the GPIO or the terminal could not be set up.
 */
int main(int argc, char *argv[]) {

	if (argc < 2) {
        safe_console_error("Usage: %s <GPIO_chip> [GPIO_pin] [MAX_RPM]\n", argv[0]);
        return 1;
    }

    program_name = argv[0];

    const char *chip_path = (argc >= 2) ? argv[1] : GPIO_CHIP;
    offset = GPIO_PIN;
    max_rpm = MAX_RPM_DEFAULT;
    if (argc >= 3) { // Reject text and negative numbers, atoi() would turn them into 0 or a huge pin number.
        char *end = NULL;
        long pin = strtol(argv[2], &end, 10);
        if (end == argv[2] || *end != '\0' || pin < 0 || pin > 1023) {
            safe_console_error("Invalid GPIO pin '%s'\n", argv[2]);
            return 1;
        }
        offset = (unsigned int)pin;
    }
    if (argc >= 4) {
        char *end = NULL;
        long rpm = strtol(argv[3], &end, 10);
        if (end == argv[3] || *end != '\0' || rpm < MIN_RPM || rpm > 1000000) {
            safe_console_error("Invalid max RPM '%s'\n", argv[3]);
            return 1;
        }
        max_rpm = (int)rpm;
    }

    if (max_rpm < MIN_RPM) {
        safe_console_error("max_rpm must be >= %d\n", MIN_RPM);
        return 1;
    }
    if (current_rpm > max_rpm) current_rpm = max_rpm;

    // Sanity check: the pulse must fully complete within the tightest (max RPM) period.
    long long tightest_interval_ns = compute_interval_ns(max_rpm);
    if (tightest_interval_ns > 0 && PULSE_WIDTH_NS >= tightest_interval_ns) {
        safe_console_error(
            "PULSE_WIDTH_NS (%lld ns) does not fit inside the pulse period at max_rpm=%d "
            "(%lld ns). Lower max_rpm, reduce PULSE_WIDTH_NS, or reduce PULSES_PER_REV.\n",
            PULSE_WIDTH_NS, max_rpm, tightest_interval_ns);
        return 1;
    }

    chip = gpiod_chip_open(chip_path);
    if (!chip) {
        perror("gpiod_chip_open");
        cleanup_and_exit(1);
    }

#ifdef GPIOD_V2
    settings = gpiod_line_settings_new();
    if (!settings) { perror("settings"); cleanup_and_exit(1); }
    gpiod_line_settings_set_active_low(settings, false); // Sets active high to 3.3V.
    gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(settings, GPIOD_LINE_VALUE_INACTIVE);

    line_cfg = gpiod_line_config_new();
    if (!line_cfg) { perror("line_cfg"); cleanup_and_exit(1); }

    req_ret = gpiod_line_config_add_line_settings(line_cfg, &offset, 1, settings);
    if (req_ret) { perror("add line settings"); cleanup_and_exit(1); }

    request = gpiod_chip_request_lines(chip, NULL, line_cfg);
    if (!request) { perror("request lines"); cleanup_and_exit(1); }
    gpiod_line_config_free(line_cfg); // Free this struct.
    line_cfg = NULL;                  // cleanup_and_exit() frees these again if they are not NULL.
    gpiod_line_settings_free(settings); // Free this struct.
    settings = NULL;
#else
    gpio_line = gpiod_chip_get_line(chip, offset);
    if (!gpio_line) { perror("get line"); cleanup_and_exit(1); }

    req_ret = gpiod_line_request_output(gpio_line, "fan_rpm_sim", 0); // 0 = initial low
    if (req_ret) { perror("request output"); cleanup_and_exit(1); }

#endif

    if (enable_raw_mode() != 0) {
        cleanup_and_exit(1);
    }

    // Block signals in main (inherited by all threads)
    sigset_t block_set;
    sigemptyset(&block_set);
    sigaddset(&block_set, SIGINT);
    sigaddset(&block_set, SIGTERM);
    sigaddset(&block_set, SIGQUIT);
    pthread_sigmask(SIG_BLOCK, &block_set, NULL);

    // Initialize the pulse condition to use CLOCK_MONOTONIC
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&pulse_sleep_cond, &attr);
    pulse_cond_init = true;
    pthread_condattr_destroy(&attr);

    // Set the initial pulse interval before any thread reads it
    shared_interval_ns = compute_interval_ns(current_rpm);

    int rc = pthread_create(&sig_thread, NULL, signal_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create signal thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);
        cleanup_and_exit(1);
    } else sig_thread_created = true;

    rc = pthread_create(&send_thread, NULL, sender_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create sender thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);
        cleanup_and_exit(1);
    } else send_thread_created = true;

    rc = pthread_create(&input_thread_id, NULL, input_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create input thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);
        cleanup_and_exit(1);
    } else input_thread_created = true;

    pthread_join(sig_thread, NULL);
    sig_thread_created = false; // Already joined, so cleanup_and_exit() must not cancel and join it again.
    cleanup_and_exit(0);
    return 0; // Unreachable, quiets no-return-value warnings
}
