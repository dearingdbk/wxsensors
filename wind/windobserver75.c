/**
 * @file     windobserver75.c
 * @author   Bruce Dearing
 * @date     21/12/2026
 * @version  1.1
 * @brief    Emulates a Gill Wind Observer 75 Ultrasonic Wind Sensor.
 * @details  This program sets up a serial connection with two threads:
 * - Receiver thread: parses and responds to incoming commands
 * - Sender thread: periodically transmits data strings in continuous mode (M1-M3)
 * 			 using absolute timers to prevent schedule drift.
 *
 * @section Commands Supported commands (per Gill Wind Observer ASCII Protocol):
 * 			All interactive configuration commands must be preceded by the sensor address (e.g., A).
 * - Address Change:
 * - A to Z - sets the sensor's network address.
 * - Measurement Units:
 * - M1 - sets units to Metres per Second (m/s).
 * - M2 - sets units to Knots (knots).
 * - M3 - sets units to Miles per Hour (mph).
 * - M4 - sets units to Kilometres per Hour (km/h).
 * - M5 - sets units to Feet per Minute (fpm).
 * - Output Mode / Format:
 * - O1 - Polar + Status (Direction, Speed, Status).
 * - O2 - UV + Status (U-axis, V-axis, Status).
 * - O3 - Polar + UV + Status (Direction, Speed, U-axis, V-axis, Status).
 * - Output Rate (Continuous Modes):
 * - H1 - set output rate to 1 Hz.
 * - H2 - set output rate to 2 Hz.
 * - H3 - set output rate to 3 Hz.
 * - H4 - set output rate to 4 Hz (Default).
 * - H5 - set output rate to 5 Hz.
 * - H6 - set output rate to 6 Hz.
 * - H7 - set output rate to 7 Hz.
 * - H8 - set output rate to 8 Hz.
 * - H9 - set output rate to 9 Hz.
 * - H10 - set output rate to 10 Hz.
 * - Execution Modes:
 * - SMODE_M1 - Continuous ASCII UV output mode.
 * - SMODE_M2 - Continuous ASCII POLAR output mode (Default).
 * - SMODE_M3 - Polled ASCII UV output mode.
 * - SMODE_M4 - Polled ASCII POLAR output mode.
 * - SMODE_M5 - Continuous NMEA output mode.
 * - SMODE_M15 - Continuous Averaged ASCII POLAR output mode.
 * - SMODE_M14 - Polled Averaged ASCII POLAR output mode.
 *
 * @section Outputs Output Formats:
 * - Polar Output (Mode O1):
 *   Format:  \<STX\>\<Address\>,\<Direction\>,\<Speed\>,\<Units\>,\<Status\>,\<ETX\>\<Checksum\>\<CR\>\<LF\>
 *   Example: \\x02A,284,000.54,M,00,\\x0301\\r\\n
 *
 * - UV Output (Mode O2):
 *   Format:  \<STX\>\<Address\>,\<U-Value\>,\<V-Value\>,\<Units\>,\<Status\>,\<ETX\>\<Checksum\>\<CR\>\<LF\>
 *   Example: \\x02A,+000.12,-000.52,M,00,\\x030F\\r\\n
 *
 * - Polar + UV Output (Mode O3):
 *   Format:  \<STX\>\<Address\>,\<Direction\>,\<Speed\>,\<U-Value\>,\<V-Value\>,\<Units\>,\<Status\>,\<ETX\>\<Checksum\>\<CR\>\<LF\>
 *   Example: \\x02A,284,000.54,+000.12,-000.52,M,00,\\x030B\\r\\n
 *
 * @section  Status Status Codes:
 * - 00 - OK: Normal operation, no errors detected, heating set off.
 * - A	 - OK: NMEA data Acceptable
 * - 01 - Wind sensor axis 1 failed (one or more transducers failed).
 * - 02 - Wind sensor axis 2 failed (alternate error state).
 * - 04 - Wind sensor axis 1 and 2 failed.
 * - 08 - NVM Error.
 * - 09 - ROM Error.
 * - 51 - Measurement Average building.
 * - 62 - No power to heating module.
 * - 63 - Hardware Fault.
 * - 65 - Warning Heater supply volts too high, or pcb too hot.
 * - V  - NMEA data void.
 * - 66 - OK and heating enabled.
 * - 67 - No power to heating module.
 * - 68 - Hardware fault.
 * - 69 - Warning Heater Supply volts too high or pcb too hot.
 *
 * @section  Usage Usage:
 *			./windobserver75 \<file_path\> [serial_port_location] [baud_rate] [RS232|RS422|RS485]
 *			The serial port must match /dev/tty(S|USB|ACM|V|v|pts/)[0-9]+. Defaults: /dev/ttyUSB0, 9600 baud, RS485.
 *
 * @section  Example Example:
 *			./windobserver75 data.txt /dev/ttyUSB0 9600 RS422
 *
 * @section  Spec Sensor: Gill Wind Observer 75 Ultrasonic Anemometer
 * - High-performance, solid-state 2-axis ultrasonic wind sensor.
 * - Wind Speed Range: 0-75 m/s (0-168 mph).
 * - Wind Direction Range: 0-359° (no dead band).
 * - Technology: Ultrasonic time-of-flight measurements (4 transducers).
 * - Accuracy: Speed +/- 2% @ 12 m/s, Direction +/- 2° @ 12 m/s.
 * - Alignment: Aligned to physical North arrow on the instrument base.
 * - Operating Temperature: -55°C to +70°C (with optional heating).
 * - Output: RS-422 full duplex / RS-232 / RS-485.
 * - Default Serial Settings: 9600 Baud, 8 Data Bits, 1 Stop Bit, No Parity (8N1).
 *
 * @section  History Modifications:
 * - 07/15/2026: Refactored sender loop to use absolute pthreads timed-waits for drift-free transmission.
 * - 21/12/2026: terminate is now an atomic_bool (kill_flag removed, it was never read), the sender re-checks terminate
 *			  under the lock, shutdown wake-ups are sent under the lock, the receiver ignores EINTR and backs off on a read error,
 *			  pthread_create() errors are reported from the return code, commands may be followed by a space, usage text corrected,
 *			  Doxygen comments.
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
#include "crc_utils.h"
#include "serial_utils.h"
#include "console_utils.h"
#include "file_utils.h"
#include "windobserver75_utils.h"

#define SERIAL_PORT "/dev/ttyUSB0"   ///< Default serial port, main() takes an argument to change it.
#define BAUD_RATE   B9600            ///< Default baud rate, main() takes an argument to change it.
#define MAX_LINE_LENGTH 1024         ///< Size of the output message build buffer.
#define MAX_CMD_LENGTH 256           ///< Longest command line accepted, in characters.
#define MAX_MSG_LENGTH 512           ///< Unused.
#define CPU_WAIT_USEC 10000          ///< Receiver sleep when the port has no data, in microseconds.

#define DEBUG_MODE ///< Comment this line out to disable all debug prints.

/// @cond INTERNAL
#ifdef DEBUG_MODE
    #define DEBUG_PRINT(fmt, ...) printf("DEBUG: " fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(fmt, ...) // Becomes empty space during compilation
#endif
/// @endcond


FILE *file_ptr = NULL;  ///< Wind data file, one reading per line. Access is guarded by file_mutex.
char *file_path = NULL; ///< Path to the data file (points into argv).

/// Set to true to ask every thread to finish. Written by the signal thread and cleanup_and_exit().
atomic_bool terminate = false;

int serial_fd = -1;                    ///< Open serial port, -1 when closed.
const char *program_name = "unknown";  ///< argv[0], used in console messages.

/// The emulated sensor. Allocated in main(), freed in cleanup_and_exit(). Guarded by sensor_mutex.
WO75_sensor *sensor_one = NULL;

// Synchronization primitives
/*	MUTEX		|	OWNS
	send_mutex	|	sensor_one->mode, sensor_one->message_interval, sensor_one->last_send_time, sensor_cond
	file_mutex	|	file_ptr
*/
static pthread_mutex_t file_mutex = PTHREAD_MUTEX_INITIALIZER;   ///< Protects file_ptr / file access.
static pthread_mutex_t sensor_mutex = PTHREAD_MUTEX_INITIALIZER; ///< Protects sensor_one.
static pthread_cond_t  sensor_cond;                              ///< Wakes the sender thread. Initialised in main() to allow CLOCK_MONOTONIC.

pthread_t recv_thread; ///< Receiver thread.
pthread_t send_thread; ///< Sender thread.
pthread_t sig_thread;  ///< Signal thread.

bool recv_thread_created = false; ///< recv_thread needs joining.
bool send_thread_created = false; ///< send_thread needs joining.
bool sig_thread_created = false;  ///< sig_thread needs joining.

bool sensor_cond_init = false;    ///< sensor_cond has been initialised.

/**
 * @brief Stops the threads, releases every resource and exits the program.
 *
 * Sets @ref terminate and wakes the sender thread, joins the threads that were created, frees the sensor,
 * closes the serial port and data file, and calls exit().
 *
 * @param[in] exit_code Exit status passed to exit().
 * @note Safe to call from main() at any point during start-up; only the resources already created are released.
 */
void cleanup_and_exit(int exit_code) {
	pthread_mutex_lock(&sensor_mutex); // Lock before changing terminate to true.
    atomic_store(&terminate, true);
    if (sensor_cond_init) pthread_cond_broadcast(&sensor_cond); // Broadcast under the lock, or the sender can miss it.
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

    pthread_mutex_destroy(&file_mutex);
	pthread_mutex_destroy(&sensor_mutex);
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



// ---------------- Command handling ----------------


/**
 * @brief Splits a data file line into a ParsedMessage.
 *
 * The line is comma separated: address, direction in degrees, speed, and an optional status,
 * e.g. A,121,000.8,60. A missing status is 0 (printed as 00). The units come from the sensor.
 *
 * @param[in,out] msg   The line to parse. strtok_r() writes NULs into it.
 * @param[out]    p_msg Cleared, then filled with the parsed fields.
 *
 * @note Empty fields are skipped by strtok_r(), so a double comma shifts every later field.
 */
void parse_message(char *msg, ParsedMessage *p_msg) {
	memset(p_msg, 0, sizeof(ParsedMessage)); // zero out the ParsedMessage struct.
	char *saveptr; // Our place keeper in the msg string.
	char *token; // Where we temporarily store each token.

	// These are pulled from a text file in this format:
	// A,121,000.8,M,00
	if ((token = strtok_r(msg, ",", &saveptr))) p_msg->msg_address = (char)token[0]; // Sensor Address A-Z
	/// @cond INTERNAL
   	#define NEXT_T strtok_r(NULL, ",", &saveptr) // Small macro to keep the code below cleaner.
	/// @endcond
   	if ((token = NEXT_T)) p_msg->wind_direction = (uint16_t)atoi(token); 	// Wind Direction Polar
   	if ((token = NEXT_T)) p_msg->wind_speed = (float)atof(token); 	// Wind Speed TODO: We could use strof(token, &endptr) to be more robust.
   	if ((token = NEXT_T)) p_msg->msg_status = (uint8_t)atoi(token); 	// Sensor Message Status 00, 60, or see Appendix K
	#undef NEXT_T
    pthread_mutex_lock(&sensor_mutex); // Lock before IO on sensor_one.
	p_msg->msg_units = sensor_one->units;
    pthread_mutex_unlock(&sensor_mutex); // Unlock after IO on sensor_one.
}

/**
 * @brief Formats a wind message and sends it on the serial port.
 *
 * The message is STX, "address,direction,speed,units,status,", ETX, a two digit hex checksum, CR, LF. The checksum is
 * the XOR of every character between STX and ETX. Direction is %03d and speed %06.2f.
 *
 * @param[in] p_msg The parsed wind reading.
 */
void process_and_send(ParsedMessage *p_msg) {

    char final_msg[MAX_LINE_LENGTH];
    // Builds the msg string, from sensor struct values, and values read from provided file.
    snprintf(final_msg, sizeof(final_msg), "%c,%03d,%06.2f,%c,%02d,", p_msg->msg_address, p_msg->wind_direction, p_msg->wind_speed, p_msg->msg_units, p_msg->msg_status);
    safe_serial_write(serial_fd, "\x02%s\x03%02X\r\n", final_msg, checksumXOR(final_msg));
}

/**
 * @brief Translates a received line into a command type.
 *
 * Leading spaces are skipped and matching is case insensitive. A command character may be followed by the end of the
 * line, a space or a letter or digit, so "A", "A " and "AB" are all the poll command A. The rest of the line is copied
 * to p_cmd->raw_params, and for the single letter commands the (upper case) letter to p_cmd->sensor_id.
 *
 * @param[in]  buf The received line, NUL terminated.
 * @param[out] cmd Cleared, then filled with the command type and parameters.
 * @return The matching CommandType, or CMD_UNKNOWN.
 */
CommandType parse_command(const char *buf, ParsedCommand *cmd) {
    if (buf == NULL || cmd == NULL) return CMD_UNKNOWN;

	memset(cmd, 0, sizeof(ParsedCommand)); // zero out the contents of our ParsedCommand
    const char *ptr = buf;

	while (*ptr && isspace((unsigned char)*ptr)) ptr++; // Skip any leading whitespace.

    for (size_t i = 0; i < CMD_TABLE_SIZE; i++) {

        if (strncasecmp(ptr, cmd_table[i].name, cmd_table[i].len) == 0) {
            // Ensure exact match (don't match "R" if the command is "RESET")
            char next = ptr[cmd_table[i].len];
            if (next == '\0' || isalnum((unsigned char)next) || isspace((unsigned char)next)) { // If the command is terminated, or has additional text.
				cmd->type = cmd_table[i].type;

                if (cmd_table[i].len == 1 && isalpha((unsigned char)ptr[0])) {
                    cmd->sensor_id = (char)toupper((unsigned char)ptr[0]);
                }

				ptr += cmd_table[i].len; // Jump past command
                // Skip any spaces to point at arguments
                while (*ptr && isspace((unsigned char)*ptr)) ptr++;

				size_t param_len = strcspn(ptr, "\n\r"); // Get the size of the string, up to the \n \r
				if (param_len > sizeof(cmd->raw_params) - 1) { // Truncate if the remaining string is larger than our raw_params char*.
    				param_len = sizeof(cmd->raw_params) - 1;
				}

				strncpy(cmd->raw_params, ptr, param_len);
				cmd->raw_params[param_len] = '\0'; // Always null-terminate
                return cmd->type;
            }
        }
    }
    cmd->type = CMD_UNKNOWN;
    return CMD_UNKNOWN;
}


/**
 * @brief Acts on a parsed command and sends the response on the serial port.
 *
 * A to Z poll: send the next line of the data file as one message. ? switches a polled mode to continuous, ! switches a
 * continuous mode to polled, & replies with the sensor address, and * (configuration) does nothing yet. An unknown
 * command gets "Unrecognized command".
 *
 * @param[in] cmd   The command type returned by parse_command().
 * @param[in] p_cmd The parsed command.
 *
 * @note A poll is answered whatever letter is sent, the sensor address is not checked.
 */
void handle_command(CommandType cmd, ParsedCommand *p_cmd) {
	switch (cmd) {
		case CMD_ENABLE:
			pthread_mutex_lock(&sensor_mutex);
			if (sensor_one->mode == SMODE_M4) {
				sensor_one->mode = SMODE_M2;
			}
			if (sensor_one->mode == SMODE_M3) {
				sensor_one->mode = SMODE_M1;
			}
			if (sensor_one->mode == SMODE_M14) {
				sensor_one->mode = SMODE_M15;
			}
		    pthread_cond_broadcast(&sensor_cond); // Wake up the thread, if it was sleeping.
			pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_POLL: {
			// TODO: Kludged solution which just sends the configured sensor id, and the next line.
			(void)p_cmd;
			char *line = get_next_line_copy(file_ptr, &file_mutex);
            if (line) {
                ParsedMessage local_msg;  // LOCAL, not global
                parse_message(line, &local_msg);
                process_and_send(&local_msg);
                fflush(NULL);  // Flush all output streams
                free(line);
                line = NULL;
            }
			break;
		}
		case CMD_DISABLE:
			pthread_mutex_lock(&sensor_mutex);
			if (sensor_one->mode == SMODE_M2) {
				sensor_one->mode = SMODE_M4;
			}
			if (sensor_one->mode == SMODE_M1) {
				sensor_one->mode = SMODE_M3;
			}
			if (sensor_one->mode == SMODE_M15) {
				sensor_one->mode = SMODE_M14;
			}
		    pthread_cond_broadcast(&sensor_cond); // Wake up the thread, if it was sleeping.
			pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_UNIT_ID: {
		    char unit_id_msg[MAX_LINE_LENGTH];
			pthread_mutex_lock(&sensor_mutex);
		    snprintf(unit_id_msg, sizeof(unit_id_msg), "%c", sensor_one->address);
			pthread_mutex_unlock(&sensor_mutex);
    		safe_serial_write(serial_fd, "\x02%s\x03%02X\r\n", unit_id_msg, checksumXOR(unit_id_msg));
			break;
		}
		case CMD_CONFIG:
			// TODO: Unlikely we would need to configure the sensor on the fly.
			break;
		case CMD_UNKNOWN:
			safe_serial_write(serial_fd, "Unrecognized command\r\n");
			break;
        default:
			safe_console_error("%s: Unknown or Bad Command:\n", program_name);
            break;
    }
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
    sigaddset(&wait_set, SIGQUIT); // Ctrl+backslash

    sigwait(&wait_set, &sig);     // Blocks until a signal arrives

    atomic_store(&terminate, true);

    // Now safely wake any threads
    pthread_mutex_lock(&sensor_mutex);
    pthread_cond_broadcast(&sensor_cond);
    pthread_mutex_unlock(&sensor_mutex);

    return NULL;
}



/**
 * @brief Reads the serial port, assembles lines and runs each as a command.
 *
 * Each CR or LF terminated line is passed to parse_command() and then handle_command(). Backs off briefly when the
 * port has no data or reports a read error.
 *
 * @param[in] arg Unused.
 * @return NULL when @ref terminate is set.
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
                } else { // empty line ignore
                }
            } else {
              	  if (len < sizeof(line)-1) {
				      line[len++] = c;
                  } else {
                    	len = 0;
                  }
              }
        } else if (n < 0 && errno == EINTR) {
            continue; // Interrupted by a signal, just try again.
        } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            perror("read");
            usleep(100000); // Hard error: back off instead of spinning.
        } else {
            // no data available n == 0, avoid busy loop
            usleep(CPU_WAIT_USEC);
        }
    }
    return NULL;
}

/**
 * @brief Sends a wind message at the output rate while the sensor is in a continuous mode.
 *
 * The wait deadline is moved on by a fixed step each time, so the output does not drift. In a polled mode the thread
 * sleeps until the receiver switches the mode. It re-checks @ref terminate under sensor_mutex before each wait so a
 * shutdown wake-up cannot be lost.
 *
 * @param[in] arg Unused.
 * @return NULL when @ref terminate is set.
 */
void* sender_thread(void* arg) {
    (void)arg;
    struct timespec ts;
	bool should_send = false;
	long interval = 0;

	clock_gettime(CLOCK_MONOTONIC, &ts);

    while (!atomic_load(&terminate)) {

        pthread_mutex_lock(&sensor_mutex);

        if (atomic_load(&terminate)) { // Re-check under the lock, a wake-up sent before we got here would be lost.
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }
		// Determine if we should wait for a specific time or indefinitely
		interval = sensor_one->output_rate; // If we are in polled mode, output_rate is zero.

		long long total_nsec = (long long)ts.tv_nsec + interval;
		ts.tv_sec  += total_nsec / NS_PER_SEC; // 1000000000LL
		ts.tv_nsec  = total_nsec % NS_PER_SEC; // 1000000000LL

        if (sensor_one != NULL && !(sensor_one->mode == SMODE_M3 || sensor_one->mode == SMODE_M4 || sensor_one->mode == SMODE_M14)) {
            // Wait until that specific interval time has passed OR a signal interrupts this thread.
            pthread_cond_timedwait(&sensor_cond, &sensor_mutex, &ts);
        } else {
            // If in Polling/Stop Mode, wait indefinitely for a signal from the receiver
            pthread_cond_wait(&sensor_cond, &sensor_mutex); // pthread_cond_wait atomically releases the mutex while it sleeps, so receiver_thread can acquire sensor_mutex.
			clock_gettime(CLOCK_MONOTONIC, &ts);
        }

        if (atomic_load(&terminate)) {
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

        // is_ready_to_send() handles the interval and timing logic internally, and checks if the sensor is Polling or Continuous.
        should_send = (sensor_one != NULL && WO75_is_ready_to_send(sensor_one));

		pthread_mutex_unlock(&sensor_mutex);  // <-- UNLOCK BEFORE I/O

        // Do I/O operations WITHOUT holding the mutex
        if (should_send) {
			char *line = get_next_line_copy(file_ptr, &file_mutex);

            if (line) {
                ParsedMessage local_msg;  // LOCAL, not global
                parse_message(line, &local_msg);
                process_and_send(&local_msg);
                fflush(NULL);  // Flush all output streams
                free(line);
                line = NULL;
            }
			// Update timestamp with lock. Note: this is not a required step, as we removed this logic from WO75_is_ready_to_send().
            pthread_mutex_lock(&sensor_mutex);
            if (sensor_one != NULL) {
                clock_gettime(CLOCK_MONOTONIC, &sensor_one->last_send_time);
            }
            pthread_mutex_unlock(&sensor_mutex);
        }
    }
    return NULL;
}

/**
 * @brief Opens the data file and serial port, starts the threads and waits for a signal.
 *
 * Usage: windobserver75 \\<file_path\\> [serial_device] [baud_rate] [RS232|RS422|RS485]
 * To change an argument, supply every argument before it too.
 *
 * @param[in] argc Argument count.
 * @param[in] argv Arguments: @n
 *   file_path - data file, one reading per line. @n
 *   serial_device - must match ^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$ (see is_valid_tty()), default /dev/ttyUSB0. @n
 *   baud_rate - passed to get_baud_rate(), default 9600. @n
 *   mode - RS232, RS422 or RS485 (default).
 * @return 0 on a clean shutdown, 1 if an argument, the data file or serial port could not be used.
 */
int main(int argc, char *argv[]) {

    if (argc < 2) {
        safe_console_error("Usage: %s <file_path> [serial_device] [baud_rate] [RS232|RS422|RS485]\n", argv[0]);
        cleanup_and_exit(1);
    }
	program_name = argv[0]; // Global variable to hold the program name for console errors.
    file_path = argv[1];

    file_ptr = fopen(file_path, "r");
    if (!file_ptr) {
        safe_console_error("Failed to open file: %s\n", strerror(errno));
		cleanup_and_exit(1);
    }
    //ternary statement to set SERIAL_PORT if supplied in args or the default
    const char *device = (argc >= 3 && is_valid_tty(argv[2]) == 0) ? argv[2] : SERIAL_PORT;

    // ternary statement to set BAUD_RATE if supplied in args or default
    speed_t baud = (argc >= 4) ? get_baud_rate(argv[3]) : BAUD_RATE;

    SerialMode mode = (argc >=5) ? get_mode(argv[4]) : SERIAL_RS485; // returns RS485 by default.

    serial_fd = open_serial_port(device, baud, mode);

    if (serial_fd < 0) {
        cleanup_and_exit(1);
    }

	if (init_WO75_sensor(&sensor_one) != 0) {
        safe_console_error("Failed to initialize sensor_one\n");
	  	cleanup_and_exit(1);
    }
    // define a signal handler, to capture kill signals and instead set our volatile bool 'terminate' to true,
    // allowing our c program, to close its loop, join threads, and close our serial device.
	sigset_t block_set;
	sigemptyset(&block_set);
	sigaddset(&block_set, SIGINT);
	sigaddset(&block_set, SIGTERM);
	sigaddset(&block_set, SIGQUIT);
	pthread_sigmask(SIG_BLOCK, &block_set, NULL);

	// Initialize the send condition to use CLOCK_MONOTONIC
	pthread_condattr_t attr;
	int ret = 0;
	if ((ret = pthread_condattr_init(&attr)) != 0) {
    	fprintf(stderr, "Fatal: pthread_condattr_init failed: %d\n", ret);
	 	cleanup_and_exit(1);
	}
    if ((ret = pthread_condattr_setclock(&attr, CLOCK_MONOTONIC)) != 0) {
    	fprintf(stderr, "Fatal: pthread_condattr_setclock failed: %d\n", ret);
    	pthread_condattr_destroy(&attr);
	  	cleanup_and_exit(1);
	}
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
        atomic_store(&terminate, true); // <- needed because sig_thread is running
		cleanup_and_exit(1);
    } else recv_thread_created = true;

    rc = pthread_create(&send_thread, NULL, sender_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create sender thread: %s\n", strerror(rc));
        atomic_store(&terminate, true); // <- needed because recv_thread is running
		cleanup_and_exit(1);
    } else send_thread_created = true;

    safe_console_print("Press 'ctrl-c' to quit.\n");
	pthread_join(sig_thread, NULL);
	sig_thread_created = false;
    safe_console_print("\rProgram %s terminated.\n", program_name);
	cleanup_and_exit(0);
	return 0; // We won't get here, but it quiets verbose warnings on a no return value.
}

