/**
 * @file      tmp_rh_listen.c
 * @author    Bruce Dearing
 * @date      19/11/2025
 * @version   1.1
 * @brief     Emulates a Rotronic HC2A-S3 Temperature/Relative Humidity probe over RS-485/RS-422.
 *
 * @details   The probe is housed in an Apogee TS-100 aspirated radiation shield.
 *            This program sets up a serial connection with three threads:
 *             - Receiver thread: parses and responds to incoming commands.
 *             - Sender thread: transmits continuously when the probe is in #SMODE_M1.
 *             - Signal thread: waits for SIGINT, SIGTERM or SIGQUIT and starts an orderly shutdown.
 *
 *            All replies are sent out on the serial port.
 *
 * @par Protocol
 *            Per the Rotronic HygroClip2 protocol:
 *            @verbatim
 *            Command:  { ID Adr RDD <Checksum || }> CR
 *            Answer:   { ID Adr rdd <data fields> <Checksum || }> CR
 *            Example:  {F00RDD}
 *            Reply:    {F00rdd 001; 4.45;%RH;000;=; 20.07;C;000;=;nc;---.-;C;000; ;001;V1.7-1;0060568338;HC2-S3 ;000;<checksum>
 *            @endverbatim
 *            The reply carries relative humidity (%RH), temperature (degrees C),
 *            alarm status, trend characters and a checksum character.
 *
 * @par Data file
 *            One record per line, comma separated: `RH,RH alarm,Temp,Temp alarm,Alarm byte`, e.g. `4.45,0,20.07,0,0`.
 *            RH and Temp are required numbers; the three alarm fields default to 0 when empty or missing.
 *            Lines that cannot be read as numbers are skipped with an error on stderr.
 *            At the end of the file reading starts again from the first line.
 *
 * @par Usage
 *            @code
 *            tmp_rh_listen <file_path>
 *            tmp_rh_listen <file_path> <serial_port> <baud_rate> <RS422|RS485>
 *            @endcode
 *            With only the file given the port is /dev/ttyUSB0 at 19200 baud, RS-485.
 *            The port must match `^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$` (checked by is_valid_tty()).
 *
 * @par Sensor
 *            Rotronic HC2A-S3 HygroClip2 probe
 *            - Digital temperature and relative humidity probe
 *            - Temperature range: -50 to +100 degrees C (accuracy +/-0.1 degrees C)
 *            - Humidity range: 0-100 %RH (accuracy +/-0.8 %RH)
 *            - Output: digital RS-485
 *            - Default baud rate: 19200
 *            - Default protocol: RS-485 half-duplex
 *
 * @par Housing
 *            Apogee TS-100 aspirated radiation shield
 *            - Fan-aspirated design for accurate ambient readings
 *            - Minimises solar radiation effects on temperature measurement
 *            - 12 VDC fan operation
 *
 * @par Mods
 *   - 19/11/2025 1.0 Initial version.
 *   - 18/12/2026 1.1 Review fixes:
 *       - `terminate` is an atomic_bool.
 *       - Reply text now says `%RH` (was `%rh`), matching the probe.
 *       - Data lines that are blank or non-numeric are skipped instead of being sent as 0.00.
 *       - Empty fields in a data line no longer shift later fields.
 *       - Command address must be two digits, 00-99.
 *       - Sender thread no longer spins when in continuous mode and checks `terminate` under the lock before waiting.
 *       - Receiver thread sleeps after a hard read error instead of spinning.
 *       - pthread_create() failures report the returned error code (it does not set errno).
 *       - Case label in handle_command() now has a block, as C requires before C23.
 *       - Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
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
#include <math.h>
#include "serial_utils.h"
#include "console_utils.h"
#include "file_utils.h"
#include "crc_utils.h"
#include "hc2a_utils.h"

/**
 * @defgroup hc2a_config Program configuration
 * @brief    Compile-time defaults and buffer sizes.
 * @{
 */
#define SERIAL_PORT "/dev/ttyUSB0"   /**< Default serial device, used when main() is not given a valid one. */
#define BAUD_RATE   B19200           /**< Default baud rate, used when main() is not given one. */
#define MAX_LINE_LENGTH 1024         /**< Reserved: longest data-file line. Currently unused here (file_utils.c has its own). */
#define MAX_CMD_LENGTH 256           /**< Size of the receive buffer, and of the copy parse_command() works on. */
#define MAX_MSG_LENGTH 512           /**< Size of the reply buffer built by process_and_send(). */
/** @} */

/**
 * @def DEBUG_MODE
 * @brief Define to enable DEBUG_PRINT(); comment the definition out to remove every debug print.
 */
#define DEBUG_MODE

/**
 * @def DEBUG_PRINT
 * @brief printf-style debug output prefixed with "DEBUG: ". Expands to nothing when #DEBUG_MODE is not defined.
 * @param fmt  printf format string.
 * @param ...  Format arguments.
 */
#ifdef DEBUG_MODE
    #define DEBUG_PRINT(fmt, ...) printf("DEBUG: " fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(fmt, ...) // Becomes empty space during compilation
#endif

/**
 * @defgroup hc2a_globals Shared program state
 * @brief    Globals shared by the threads.
 * @{
 */
FILE *file_ptr = NULL;   /**< Data file being replayed. Access is serialised by file_mutex. */
char *file_path = NULL;  /**< Path of the data file, taken from argv[1]. */

/**
 * @brief Set to true to ask every thread to finish.
 * @details An atomic_bool because it is written by the signal thread (and by cleanup_and_exit())
 *          while the other threads read it. Waiting threads must also be woken through
 *          #sensor_cond, and must re-check this flag while holding #sensor_mutex before waiting.
 */
atomic_bool terminate = false;

int serial_fd = -1;                    /**< Open serial port, or -1 when closed. */
const char *program_name = "unknown";  /**< argv[0], used in console messages. */
HC2A_sensor *sensor_one = NULL;        /**< The emulated sensor. Allocated by init_HC2A_sensor(); freed in cleanup_and_exit(). */
/** @} */

/**
 * @defgroup hc2a_sync Synchronisation primitives
 * @brief    Mutexes and condition variable shared by the threads.
 * @{
 */
static pthread_mutex_t file_mutex = PTHREAD_MUTEX_INITIALIZER;   /**< Protects #file_ptr / file access. */
static pthread_mutex_t sensor_mutex = PTHREAD_MUTEX_INITIALIZER; /**< Protects #sensor_one and the sender's wait. */
static pthread_cond_t  sensor_cond; /**< Wakes the sender thread. Initialised in main() so it can use CLOCK_MONOTONIC. */
/** @} */

/**
 * @defgroup hc2a_threads Thread handles
 * @brief    Thread handles and flags saying whether each thread was started.
 * @{
 */
pthread_t recv_thread;  /**< Receiver thread, see receiver_thread(). */
pthread_t send_thread;  /**< Sender thread, see sender_thread(). */
pthread_t sig_thread;   /**< Signal thread, see signal_thread(). */

bool recv_thread_created = false;  /**< True once #recv_thread has been started and not yet joined. */
bool send_thread_created = false;  /**< True once #send_thread has been started and not yet joined. */
bool sig_thread_created = false;   /**< True once #sig_thread has been started and not yet joined. */

bool sensor_cond_init = false;     /**< True once #sensor_cond has been initialised. */
/** @} */


/**
 * @brief   Stops the threads, releases every resource and exits the program.
 *
 * @param[in] exit_code  Exit status passed to exit().
 *
 * @details Sets #terminate and wakes the sender, joins the receiver, sender and signal
 *          threads (the signal thread is cancelled first), destroys the mutexes and
 *          condition variable, frees the sensor, flushes and closes the serial port,
 *          closes the data file, then calls the console and serial cleanup functions.
 *
 * @note    Does not return. Safe to call at any point in main(), including before the
 *          threads or the condition variable exist.
 */
void cleanup_and_exit(int exit_code) {
    pthread_mutex_lock(&sensor_mutex);
    atomic_store(&terminate, true);
    if (sensor_cond_init) pthread_cond_broadcast(&sensor_cond);
    pthread_mutex_unlock(&sensor_mutex);

    if (recv_thread_created) {
        pthread_join(recv_thread, NULL);
        recv_thread_created = false;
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

    pthread_mutex_destroy(&sensor_mutex);
    pthread_mutex_destroy(&file_mutex);
    if (sensor_cond_init) pthread_cond_destroy(&sensor_cond);

    if (sensor_one) free(sensor_one);
    // Close resources
    if (serial_fd >= 0) {
        tcflush(serial_fd, TCOFLUSH);
        close(serial_fd);
    }
    if (file_ptr) fclose(file_ptr);
    // Cleanup utilities
    console_cleanup();
    serial_utils_cleanup();
    exit(exit_code);
}

/**
 * @brief   Splits the next comma-separated field off a string, keeping empty fields.
 *
 * @param[in,out] cursor  Points at the start of the unread text. Updated to the start of the
 *                        next field, or set to NULL after the last field.
 *
 * @return  The NUL-terminated field, or NULL if @p cursor is already NULL.
 *
 * @note    Unlike strtok_r(), consecutive commas give an empty field rather than being skipped,
 *          so `45.0,,22.1` keeps 22.1 in the third position. The text is modified in place.
 */
static char *next_field(char **cursor) {
    char *start = *cursor;
    if (!start) return NULL;
    char *comma = strchr(start, ',');
    if (comma) {
        *comma = '\0';
        *cursor = comma + 1;
    } else {
        *cursor = NULL;
    }
    return start;
}

/**
 * @brief   Reads a field as a finite floating point number.
 *
 * @param[in]  field  Field text, may be NULL.
 * @param[out] out    Receives the value when the function returns true.
 *
 * @return  true if the whole field (ignoring surrounding white space) is a finite number.
 */
static bool parse_float_field(const char *field, float *out) {
    if (!field) return false;
    char *end = NULL;
    float val = strtof(field, &end);
    if (end == field) return false;
    while (isspace((unsigned char)*end)) end++;
    if (*end != '\0') return false;
    if (!isfinite(val)) return false;
    *out = val;
    return true;
}

/**
 * @brief   Reads an alarm field as an unsigned 8 bit value.
 *
 * @param[in] field  Field text, may be NULL or empty.
 *
 * @return  The value clamped to 0-255; 0 if the field is missing, empty or not a number.
 */
static uint8_t parse_u8_field(const char *field) {
    if (!field) return 0;
    long v = strtol(field, NULL, 10);
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

/**
 * @brief   Splits a data-file line into a #ParsedMessage.
 *
 * @param[in,out] msg        The line to parse. It is modified (commas are replaced by NULs).
 * @param[out]    p_message  Receives the parsed values. It is zeroed first.
 *
 * @return  true if both the relative humidity and temperature fields were valid numbers;
 *          false for a blank or malformed line, in which case @p p_message must not be sent.
 *
 * @details Line format: `RH,RH Alarm,Temp,Temp Alarm,Alarm Byte`, e.g. `4.45,0,20.07,0,0`.
 *          Missing or empty alarm fields are 0 and values above 255 are clamped.
 *
 * @pre     @p msg is a writable NUL-terminated string and @p p_message is allocated by the caller.
 */
bool parse_message(char *msg, ParsedMessage *p_message) {
    memset(p_message, 0, sizeof(ParsedMessage)); // zero out the ParsedMessage struct.
    char *cursor = msg;

    bool rh_ok   = parse_float_field(next_field(&cursor), &p_message->rel_humidity);   // Relative Humidity.
    p_message->rh_alarm = parse_u8_field(next_field(&cursor));                         // RH Alarm Status.
    bool temp_ok = parse_float_field(next_field(&cursor), &p_message->temperature);    // Temperature.
    p_message->temp_alarm = parse_u8_field(next_field(&cursor));                       // Temperature Alarm.
    p_message->alarm_byte = parse_u8_field(next_field(&cursor));                       // Alarm Byte.

    return rh_ok && temp_ok;
}


/**
 * @brief   Formats one data message, appends the checksum character and CR, and sends it on the serial port.
 *
 * @param[in] msg  Parsed values to send. Does nothing if NULL.
 *
 * @details The reply has the form
 *          `{<ID><addr>rdd <probe>; <RH>;%RH;<alarm>;<trend>; <T>;°C;<alarm>;<trend>;nc;---.- ;°C;000; ;<device>;<firmware>;<serial>;<name>;<alarm byte>;`
 *          followed by the checksum character and CR. The degree sign is sent as the single byte 0xB0.
 *          The trend characters are worked out here from the sensor's trend history.
 *
 * @pre     #sensor_one is initialised and the serial port is open.
 * @post    #sensor_one trend histories are updated (under #sensor_mutex).
 *
 * @note    The sensor is copied under the lock and the serial write happens outside it.
 */
void process_and_send(ParsedMessage *msg) {

    if (msg == NULL || sensor_one == NULL) return;
    char msg_buffer[MAX_MSG_LENGTH]; // 512
    HC2A_sensor local_sensor;
    pthread_mutex_lock(&sensor_mutex);
    char rh_char   = trend_tracker_update(&sensor_one->rh_trend, msg->rel_humidity);
    char temp_char = trend_tracker_update(&sensor_one->temp_trend, msg->temperature);
    local_sensor = *sensor_one;
    pthread_mutex_unlock(&sensor_mutex);

    snprintf(msg_buffer, sizeof(msg_buffer), "{%c%02urdd\x20%03u;\x20%.2f;%%rh;%03u;%c;\x20%.2f;\xB0" "C;%03u;%c;nc;---.-\x20;\xB0" "C;000;\x20;%03u;%s;%s;%s\x20\x20\x20\x20\x20\x20\x20\x20;%03u;",
                                                            (char)local_sensor.unit_ident,  // Unit Identifier 'F'
                                                            (unsigned int)local_sensor.address,
                                                            (unsigned int)local_sensor.probe_type,
                                                            (float)msg->rel_humidity,       // RH
                                                            (unsigned int)msg->rh_alarm,
                                                            (char)rh_char,
                                                            (float)msg->temperature,
                                                            (unsigned int)msg->temp_alarm,
                                                            (char)temp_char,
                                                            (unsigned int)local_sensor.device_type,
                                                            local_sensor.firmware_version,
                                                            local_sensor.serial_number,
                                                            local_sensor.device_name,
                                                            (unsigned int)msg->alarm_byte);
    char calc_checksum = checksum(msg_buffer);
    safe_serial_write(serial_fd, "%s%c\r", msg_buffer, calc_checksum);

}

/**
 * @brief   Reads the next data line, parses it and sends it, reporting any problem on stderr.
 *
 * @details Shared by handle_command() (reply to `RDD`) and sender_thread() (continuous output)
 *          so both treat a bad line the same way.
 *
 * @note    Nothing is sent if the file is empty or the line is not valid data.
 */
static void send_next_data_line(void) {
    char *line = get_next_line_copy(file_ptr, &file_mutex);
    if (!line) {
        safe_console_error("ERR: Empty file\r\n");
        return;
    }
    ParsedMessage local_msg;  // LOCAL, not global
    if (parse_message(line, &local_msg)) {
        process_and_send(&local_msg);
        fflush(NULL);  // Flush all output streams
    } else {
        safe_console_error("ERR: Skipped invalid data line: \"%s\"\r\n", line);
    }
    free(line);
}

/**
 * @brief   Translates a received command string into a #CommandType.
 *
 * @param[in]  buf  The received text, e.g. `{F00RDD}`. May start with `|` (slave-mode prefix). May be NULL.
 * @param[out] cmd  Receives the parsed command. It is zeroed first, so `type` is #CMD_UNKNOWN on failure.
 *
 * @return  The recognised #CommandType, or #CMD_UNKNOWN.
 *
 * @details Accepted form: `{` + unit identifier (a letter, or a space meaning "all units") +
 *          two address digits `00`-`99` + mnemonic from #cmd_table. A closing `}` or a
 *          checksum character after the mnemonic is accepted. The mnemonic is matched
 *          case-insensitively against the start of what follows the address.
 *
 * @note    The identifier and address are stored in @p cmd but are not yet compared with the
 *          emulated sensor, so the sensor answers any command it can read.
 */
CommandType parse_command(const char* buf, ParsedCommand *cmd) {
    memset(cmd, 0, sizeof(ParsedCommand));
    cmd->type = CMD_UNKNOWN;
    if (buf == NULL) return CMD_UNKNOWN;
    char local_buf[MAX_CMD_LENGTH];
    strncpy(local_buf, buf, MAX_CMD_LENGTH - 1);
    local_buf[MAX_CMD_LENGTH - 1] = '\0';

    char *p = local_buf;
    char *saveptr = NULL; // Our place keeper in the msg string.
    char *token = NULL; // Where we temporarily store each token.

    // Commands come in this format |{F00RDD}<CR>
    if (*p == '|') p++; // Skip past the first vertical bar, this is used with multiple sensors in slave mode.
    if (*p == '{') {
        p++; // Skip past the curly bracket to start looking at the address.

        if (*p == ' ') {
            p++; // Here the space represents an unknown identifier, all sensors will broadcast.
        } else if (isalpha((unsigned char)*p)) {
            cmd->cmd_unit_ident = (char)toupper((unsigned char)*p);
            p++;
        }

        // The address is exactly two digits, 00-99.
        if (!isdigit((unsigned char)p[0]) || !isdigit((unsigned char)p[1])) {
            return CMD_UNKNOWN;
        }
        cmd->sensor_id = (uint8_t)((p[0] - '0') * 10 + (p[1] - '0'));
        p += 2;

        if ((token = strtok_r(p, "}\r", &saveptr))) {

            for (size_t i = 0; i < CMD_TABLE_SIZE; i++) {
                if (strncasecmp(token, cmd_table[i].name, cmd_table[i].len) == 0) {
                    cmd->type = cmd_table[i].type;
                    return cmd->type;
                }
            }
        }
    }
    cmd->type = CMD_UNKNOWN;
    return CMD_UNKNOWN;
}


/**
 * @brief   Carries out one received command and sends the response on the serial port.
 *
 * @param[in] cmd    The command to handle.
 * @param[in] p_cmd  The parsed command details. Not used yet.
 *
 * @details `RDD` replies with the next record from the data file. The other commands
 *          (`REN`, `HCA`, `LGC`, `ERD`, `TID`, `HRD`) are recognised but not implemented
 *          and send nothing. Anything else prints a message on the console.
 */
void handle_command(CommandType cmd, ParsedCommand *p_cmd) {
    (void) p_cmd;
    switch (cmd) {
        case CMD_RDD: {
            send_next_data_line();
            break;
        }
        case CMD_REN:
            //  TODO:
            break;
        case CMD_HCA:
            // TODO:
            break;
        case CMD_LGC:
            // TODO:
            break;
        case CMD_ERD:
            // TODO:
            break;
        case CMD_TID:
            // TODO:
            break;
        case CMD_HRD:
            // TODO:
            break;
        default:
            safe_console_print("CMD: Unknown command\n");
            break;
    }
}


// ---------------- Threads ----------------

/**
 * @brief   Signal thread: waits for SIGINT, SIGTERM or SIGQUIT and starts the shutdown.
 *
 * @param[in] arg  Unused.
 *
 * @return  NULL.
 *
 * @details Blocks in sigwait(). On a signal it sets #terminate and wakes the sender through
 *          #sensor_cond. main() is waiting to join this thread, then calls cleanup_and_exit().
 *
 * @pre     The three signals are blocked in every thread (main() does this before creating threads).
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
    pthread_mutex_lock(&sensor_mutex);
    pthread_cond_broadcast(&sensor_cond);
    pthread_mutex_unlock(&sensor_mutex);

    return NULL;

}


/**
 * @brief   Receiver thread: reads commands from the serial port and answers them.
 *
 * @param[in] arg  Unused.
 *
 * @return  NULL when #terminate is set.
 *
 * @details Collects characters until a CR or LF, passes the line to parse_command() and
 *          then handle_command(). A line longer than #MAX_CMD_LENGTH is discarded.
 *          The port is read with VMIN=0, VTIME=1, so read() returns about every 0.1 s and
 *          the thread notices #terminate promptly. After a read error other than "try again"
 *          it pauses for 0.1 s so a failed port cannot spin the CPU.
 */
void* receiver_thread(void* arg) {
    (void)arg;
    char line[MAX_CMD_LENGTH];
    size_t len = 0;

    while (!atomic_load(&terminate)) {
        char c;
        int n = read(serial_fd, &c, 1);
        if (n > 0) {
            if (c == '\r' || c == '\n') {
                if (len > 0) {
                    line[len] = '\0'; // Terminate with NULL for safety.
                    ParsedCommand local_cmd;
                    CommandType cmd_type = parse_command(line, &local_cmd);
                    handle_command(cmd_type, &local_cmd); // handle received command here.
                    len = 0;
                }
            } else if (len < sizeof(line)-1) {
                line[len++] = c;
            } else len = 0;
        } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            perror("read");
            usleep(100000); // Hard error: back off instead of spinning.
        } else {
            // no data available, avoid busy loop
            usleep(10000);
        }
    }
    return NULL;
}



/**
 * @brief   Sender thread: transmits data continuously while the probe is in #SMODE_M1.
 *
 * @param[in] arg  Unused.
 *
 * @return  NULL when #terminate is set.
 *
 * @details In #SMODE_M1 the thread waits until `last_send_time + output_rate` (an absolute
 *          CLOCK_MONOTONIC deadline), then sends the next data line. In #SMODE_M2 (the
 *          default) it waits on #sensor_cond with no timeout, so it does nothing until
 *          shutdown. Before every wait it re-checks #terminate while holding #sensor_mutex,
 *          so a shutdown request that arrives between the loop test and the wait is not lost.
 *          `last_send_time` is stamped when the decision to send is made, not after the
 *          serial write, so the interval does not grow by the time the write takes.
 *          The serial and file I/O happen without the mutex held.
 */
void* sender_thread(void* arg) {
    (void)arg;
    struct timespec ts;
    bool should_send = false;

    while (!atomic_load(&terminate)) {
        pthread_mutex_lock(&sensor_mutex);

        // A shutdown requested before we got the lock must not be slept through.
        if (atomic_load(&terminate)) {
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

        // Determine if we should wait for a specific time or indefinitely
        if (sensor_one != NULL && sensor_one->mode == SMODE_M1) {
            // Absolute deadline: last send time + output interval.
            long long rate_ns = (sensor_one->output_rate > 0) ? sensor_one->output_rate : HC2A_DEFAULT_OUTPUT_RATE_NS;
            long long total_ns = (long long)sensor_one->last_send_time.tv_nsec + rate_ns;
            ts.tv_sec  = sensor_one->last_send_time.tv_sec + (time_t)(total_ns / NS_PER_SEC);
            ts.tv_nsec = (long)(total_ns % NS_PER_SEC);
            // Wait until that time arrives OR we are woken for shutdown
            pthread_cond_timedwait(&sensor_cond, &sensor_mutex, &ts);
        } else {
            // If in Polling/Stop Mode, wait indefinitely for a signal from the receiver
            pthread_cond_wait(&sensor_cond, &sensor_mutex);
        }

        if (atomic_load(&terminate)) {
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

        // HC2A_is_ready_to_send() checks the mode and the output interval.
        should_send = (sensor_one != NULL && HC2A_is_ready_to_send(sensor_one));
        if (should_send) {
            clock_gettime(CLOCK_MONOTONIC, &sensor_one->last_send_time);
        }

        pthread_mutex_unlock(&sensor_mutex);  // <-- UNLOCK BEFORE I/O

        // Do I/O operations WITHOUT holding the mutex
        if (should_send) {
            send_next_data_line();
        }
    }
    return NULL;
}

/**
 * @brief   Program entry point: opens the data file and serial port, starts the threads and waits for a signal.
 *
 * @param[in] argc  Argument count; at least 2.
 * @param[in] argv  `argv[1]` data file path (required).
 *                  `argv[2]` serial device, must match `^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$`
 *                  (checked by is_valid_tty()); default #SERIAL_PORT.
 *                  `argv[3]` baud rate, converted by get_baud_rate(); default #BAUD_RATE.
 *                  `argv[4]` `RS422` or `RS485`, converted by get_mode(); default RS-485.
 *
 * @return  0 after a clean shutdown, 1 on a missing argument or any start-up failure.
 *          Every exit goes through cleanup_and_exit().
 *
 * @note    An invalid `argv[2]` silently falls back to #SERIAL_PORT.
 *          Signals are blocked before the threads are created so only the signal thread receives them.
 *          pthread_create() returns its error code rather than setting errno, so the code is
 *          what is reported.
 */
int main(int argc, char *argv[]) {

    if (argc < 2) {
        safe_console_error("Usage: %s <file_path> <serial_device> <baud_rate> <RS422|RS485>\n", argv[0]);
        cleanup_and_exit(1);
    }

    program_name = argv[0]; // Global variable to hold the program name for console errors.
    file_path = argv[1]; // gets the supplied file path

    file_ptr = fopen(file_path, "r");
    if (!file_ptr) {
        safe_console_error("Failed to open file: %s\n", strerror(errno));
        cleanup_and_exit(1);
    }
    //ternary statement to set SERIAL_PORT if supplied in args or the default
    const char *device = (argc >= 3 && is_valid_tty(argv[2]) == 0) ? argv[2] : SERIAL_PORT;

    // ternary statement to set BAUD_RATE if supplied in args or default
    speed_t baud = (argc >= 4) ? get_baud_rate(argv[3]) : BAUD_RATE;

    // ternary statement to set Serial Protocol if supplied in args or default
    SerialMode mode = (argc >= 5) ? get_mode(argv[4]) : SERIAL_RS485; // returns RS485 by default.

    serial_fd = open_serial_port(device, baud, mode);

    if (serial_fd < 0) {
        cleanup_and_exit(1);
    }

    if (init_HC2A_sensor(&sensor_one) != 0) {
        safe_console_error("Failed to initialize sensor_one\n");
        cleanup_and_exit(1);
    }

    // Block signals in main (inherited by all threads)
    sigset_t block_set;
    sigemptyset(&block_set);
    sigaddset(&block_set, SIGINT);
    sigaddset(&block_set, SIGTERM);
    sigaddset(&block_set, SIGQUIT);
    pthread_sigmask(SIG_BLOCK, &block_set, NULL);


    // Initialize the send condition to use CLOCK_MONOTONIC
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&sensor_cond, &attr); // Initialize the global variable here
    sensor_cond_init = true;
    pthread_condattr_destroy(&attr);

    int rc = pthread_create(&sig_thread, NULL, signal_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create signal thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);
        cleanup_and_exit(1);
    } else sig_thread_created = true;

    rc = pthread_create(&recv_thread, NULL, receiver_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create receiver thread: %s\n", strerror(rc));
        atomic_store(&terminate, true); // needed because sig_thread is running
        cleanup_and_exit(1);
    } else recv_thread_created = true;


    rc = pthread_create(&send_thread, NULL, sender_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create sender thread: %s\n", strerror(rc));
        atomic_store(&terminate, true); // needed because recv_thread is running
        cleanup_and_exit(1);
    } else send_thread_created = true;


    safe_console_print("Press 'ctrl-c' to quit.\n");
    pthread_join(sig_thread, NULL); // Wait until signal thread joins.
    sig_thread_created = false;
    safe_console_print("\rProgram %s terminated.\n", program_name);
    cleanup_and_exit(0);
    return 0; // We won't get here, but it quiets verbose warnings on a no return value.
}
