/**
 * @file      ptb330.c
 * @author    Bruce Dearing
 * @date      16/01/2026
 * @version   1.1
 * @brief     Emulates a Vaisala PTB330 Digital Barometer over RS-232/RS-485/RS-422.
 *
 * @details   This program sets up a serial connection with three threads:
 *             - Receiver thread: parses and responds to incoming Vaisala serial commands.
 *             - Sender thread: periodically transmits data while the sensor is in RUN mode.
 *             - Signal thread: waits for SIGINT, SIGTERM or SIGQUIT and starts an orderly shutdown.
 *
 * @par Commands
 *            Commands marked "(stub)" are recognised but do nothing yet.
 *
 *            Measurement:
 *            - `R`        Start continuous output (RUN mode).
 *            - `S`        Stop continuous output (STOP mode).
 *            - `SEND`     Request a single measurement message.
 *            - `INTV`     Set the continuous output interval, 0-255 with unit s, min, h or d.
 *
 *            Information:
 *            - `?`        Show device information.
 *            - `VERS`     Display product name and software version.
 *            - `SNUM`     Show serial numbers for the device and modules.
 *            - `BNUM`     Show batch numbers for the device and modules.
 *            - `ERRS`, `HELP`, `LOCK`, `MODS`, `CON`, `RESET` (stub).
 *
 *            Configuration:
 *            - `UNIT <u>` or `UNIT <q> <u>`  Set units (hPa, mbar, bar, kPa, Pa, inHg, mmH2O, inH2O, mmHg, torr, psi).
 *            - `FORM <str>`   Set the custom output format string; `FORM` shows it, `FORM ??` lists the variables.
 *            - `SMODE <m>`    Set the mode (STOP, POLL, RUN, SEND).
 *            - `ADDR <a>`     Set the device address for RS-485 networking (0-255).
 *            - `SERI <b p d s>` Set baud, parity, data bits and stop bits. Only stored and reported.
 *            - `ECHO <on/off>` Set the echo flag. Only stored and reported.
 *            - `OPEN <addr>`, `CLOSE`  Open or close the line in POLL mode.
 *            - `SDELAY` (stub).
 *
 *            Aeronautical and adjustment (stub): `HHCP`, `HQNH`, `HQFE`, `TQFE`, `PSTAB`, `AVRG`,
 *            `DPMAX`, `ICAOQNH`, `SCOM`, and the calibration, logging and analog/relay commands.
 *
 * @par Output format
 *            Configurable with the FORM command. The default is described at OUTPUT_STRING in
 *            ptb330_utils.c. Line termination comes from `\R\N` in the FORM string and a further
 *            CR LF is always added after each message.
 *            Default serial settings: 4800 baud, 8N1.
 *
 * @par Networking (RS-485)
 *            Address-based polling for up to 255 devices: `OPEN <addr>`, `CLOSE`.
 *            `SEND <addr>` is not yet filtered by address.
 *
 * @par Data file
 *            One record per line, comma separated, see ParsedMessage:
 *            `P1,P2,P3,TP1,TP2,TP3,Err1,Err2,Err3,Pavg,Trend,Tendency`
 *            e.g. `1013.25,1013.24,1013.26,23.4,23.5,23.2,0,0,0,1013.25,0.00,0`.
 *            Reading starts again from the first line at the end of the file.
 *
 * @par Usage
 *            @code
 *            ptb330 <file_path>
 *            ptb330 <file_path> <serial_port> <baud_rate> <RS422|RS485>
 *            @endcode
 *            With only the file given the port is /dev/ttyUSB0 at 4800 baud, RS-485.
 *            The port must match `^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$` (checked by is_valid_tty()).
 *
 * @par Sensor
 *            Vaisala PTB330 BAROCAP Digital Barometer
 *            - Sensor tech: Vaisala BAROCAP (silicon capacitive absolute pressure)
 *            - Redundancy: 1, 2 or 3 internal sensors (Class A or Class B)
 *            - Range: 500-1100 hPa (standard), 50-1100 hPa (extended)
 *            - Accuracy: +/-0.10 hPa (Class A at 20 degrees C)
 *            - Resolution: 0.01 hPa (Class A)
 *            - Long-term stability: +/-0.1 hPa/year
 *            - Operating temperature: -40 to +60 degrees C
 *            - Output: RS-232, RS-485, RS-422, USB, or analog (optional)
 *
 * @note      The PTB330 calculates the WMO pressure trend/tendency (3-hour history) and supports
 *            a PA11A emulation mode for legacy system replacement.
 *
 * @par Mods
 *   - 16/01/2026 1.0 Initial version.
 *   - 18/12/2026 1.1 Review fixes:
 *       - SERI, UNIT (query) and FORM (set) no longer lock the sensor mutex twice or leave it
 *         locked, which froze the receiver thread and blocked shutdown.
 *       - INTV echoes the value entered (it printed seconds next to the unit label); minutes,
 *         hours and days now send on time (see ptb330_utils.c) and the day multiplier no longer overflows.
 *       - Added the `S` (stop) command; `lcp3` and `delete` now match.
 *       - INFO shows the current date and uses re-entrant localtime_r().
 *       - SERI reads the sensor settings under the lock before printing.
 *       - Sender thread re-checks `terminate` under the mutex before waiting.
 *       - Receiver thread backs off after a hard read error.
 *       - pthread_create() errors report the returned code; recv_thread is no longer joined twice.
 *       - Declarations after case labels are now inside braces.
 *       - Doxygen comments.
 *       - `terminate` is an atomic_bool (atomic_store()/atomic_load()).
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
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
#include "ptb330_utils.h"

/**
 * @defgroup ptb330_config Program configuration
 * @brief    Compile-time defaults and buffer sizes.
 * @{
 */
#define SERIAL_PORT "/dev/ttyUSB0"   /**< Default serial device; main() can take a new one as an argument. */
#define BAUD_RATE   B4800            /**< Default baud rate; main() can take a new one as an argument. */
#define MAX_CMD_LENGTH 256           /**< Size of the receive buffer. */
#define MAX_MSG_LENGTH 512           /**< Size of the buffer a data message is built in. */
#define CPU_WAIT_USEC 10000          /**< Pause in microseconds when the serial port has no data. */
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
 * @defgroup ptb330_globals Shared program state
 * @brief    Globals shared by the threads.
 * @{
 */
FILE *file_ptr = NULL;   /**< Data file being replayed. Access is serialised by file_mutex. */
char *file_path = NULL;  /**< Path of the data file, taken from argv[1]. */

/**
 * @brief Set to true to ask every thread to finish.
 * @details Written by the signal thread and cleanup_and_exit(), read by the other threads.
 *          Waiting threads are woken through #sensor_cond and must re-check this flag while
 *          holding #sensor_mutex before they wait.
 */
atomic_bool terminate = false;

int serial_fd = -1;                    /**< Open serial port, or -1 when closed. */
const char *program_name = "unknown";  /**< argv[0], used in console messages. */

ptb330_sensor *sensor_one = NULL;      /**< The emulated sensor. Allocated by init_ptb330_sensor(); freed in cleanup_and_exit(). */
/** @} */

/**
 * @defgroup ptb330_sync Synchronisation primitives
 * @brief    Mutexes and condition variable shared by the threads.
 * @{
 */
static pthread_mutex_t file_mutex = PTHREAD_MUTEX_INITIALIZER;   /**< Protects #file_ptr / file access. */
static pthread_mutex_t sensor_mutex = PTHREAD_MUTEX_INITIALIZER; /**< Protects #sensor_one and the compiled FORM string. It is not recursive: never lock it twice. */
static pthread_cond_t  sensor_cond; /**< Wakes the sender thread. Initialised in main() so it can use CLOCK_MONOTONIC. */
/** @} */

/**
 * @defgroup ptb330_threads Thread handles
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
 * @details Sets #terminate and wakes the sender, joins the receiver, sender and signal threads
 *          (the signal thread is cancelled first), destroys the mutexes and condition variable,
 *          frees the sensor, flushes and closes the serial port, closes the data file, then calls
 *          the console and serial cleanup functions.
 *
 * @note    Does not return. Safe to call at any point in main(), including before the threads exist.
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

// ---------------- Command handling ----------------


/**
 * @brief   Splits a data-file line into a #ParsedMessage and adds the current sensor settings.
 *
 * @param[in,out] msg        The line to parse. It is modified (commas are replaced by NULs by strtok_r).
 * @param[out]    p_message  Receives the parsed values. It is zeroed first.
 *
 * @details Line format: `P1,P2,P3,TP1,TP2,TP3,Err1,Err2,Err3,Pavg,Trend,Tendency`,
 *          e.g. `1013.25,1013.24,1013.26,23.4,23.5,23.2,0,0,0,1013.25,0.00,0`.
 *          An error field of 1 gives #IS_ERROR; anything else gives #NO_ERROR. Missing fields stay 0.
 *          The altitude, serial number, address and units are then copied from #sensor_one
 *          while holding #sensor_mutex.
 *
 * @pre     @p msg is a writable NUL-terminated string, @p p_message is allocated by the caller
 *          and #sensor_one is initialised.
 *
 * @note    A blank or non-numeric line gives zeros rather than an error.
 */
void parse_message(char *msg, ParsedMessage *p_message) {
	memset(p_message, 0, sizeof(ParsedMessage)); // zero out the ParsedMessage struct.
	char *saveptr; // Our place keeper in the msg string.
	char *token; // Where we temporarily store each token.

	if ((token = strtok_r(msg, ",", &saveptr))) p_message->p1_pressure = atof(token);  // Set P1 pressure.
   	/// @cond INTERNAL
   	#define NEXT_T strtok_r(NULL, ",", &saveptr) // Small macro to keep the code below cleaner.
	// These are pulled from a text file in this format:
	// 1013.25,1013.24,1013.26,23.4,23.5,23.2,0,0,0,1013.25,0.00
	// P1 Pressure,P2 Pressure,P3 Pressure,P1 Temp,P2 Temp,P3 Temp,P1 Error,P2 Error, P3, Error,Pressure Average,Pressure Trend
   	if ((token = NEXT_T)) p_message->p2_pressure = atof(token); // Set P2 pressure.
   	if ((token = NEXT_T)) p_message->p3_pressure = atof(token); // Set P3 pressure.
	if ((token = NEXT_T)) p_message->p1_temperature = atof(token); // Set P1 temperature.
	if ((token = NEXT_T)) p_message->p2_temperature = atof(token); // Set P2 temperature.
	if ((token = NEXT_T)) p_message->p3_temperature = atof(token); // Set P3 temperature.
   	if ((token = NEXT_T)) { // Set P1 error.
		if (atoi(token) == 1) {
			p_message->p1_sensor_error = IS_ERROR;
		} else p_message->p1_sensor_error = NO_ERROR;
	}
   	if ((token = NEXT_T)) { // Set P2 error.
		if (atoi(token) == 1) {
			p_message->p2_sensor_error = IS_ERROR;
		} else p_message->p2_sensor_error = NO_ERROR;
	}
   	if ((token = NEXT_T)) { // Set P3 error.
		if (atoi(token) == 1) {
			p_message->p3_sensor_error = IS_ERROR;
		} else p_message->p3_sensor_error = NO_ERROR;
	}
	if ((token = NEXT_T)) p_message->p_average = atof(token); // Set Pressure Average.
	if ((token = NEXT_T)) p_message->trend = atof(token); // Set Pressure Trend.
	if ((token = NEXT_T)) p_message->tendency = atof(token); // Set Pressure Tendency.
	#undef NEXT_T
	/// @endcond
    pthread_mutex_lock(&sensor_mutex);
	p_message->altitude = sensor_one->hcp_altitude; // Update the sensor hcp_altitude.
	strncpy(p_message->serial_num, sensor_one->serial_number, MAX_SN_LEN - 1); // Copy the serial numbers over.
	p_message->serial_num[MAX_SN_LEN - 1] = '\0';
	p_message->address = sensor_one->address;
	p_message->units = sensor_one->units;
    pthread_mutex_unlock(&sensor_mutex);
}

/**
 * @brief   Formats one data message from the compiled FORM string and sends it on the serial port.
 *
 * @param[in] msg  The parsed data to send. Does nothing if NULL.
 *
 * @details The message is built by build_dynamic_output() while holding #sensor_mutex, then written
 *          without the lock followed by CR LF.
 *
 * @note    The default FORM string already ends in CR LF, so each default message is followed by a
 *          blank line.
 */
void process_and_send(ParsedMessage *msg) {

	char msg_buffer[MAX_MSG_LENGTH]; // 512
	if (msg == NULL) return;
    pthread_mutex_lock(&sensor_mutex);
	build_dynamic_output(msg, msg_buffer, sizeof(msg_buffer));
    pthread_mutex_unlock(&sensor_mutex);
	safe_serial_write(serial_fd, "%s\r\n", msg_buffer);
}

/**
 * @brief   Translates a received line into a #CommandType and its parameters.
 *
 * @param[in]  buf  The received text, e.g. `UNIT Pa`. Leading white space is skipped.
 * @param[out] cmd  Receives the result. It is zeroed first. Its `raw_params` holds the text after the command word.
 *
 * @return  The recognised command, or #CMD_UNKNOWN (also if @p buf or @p cmd is NULL).
 *
 * @details The command word is matched case-insensitively against #cmd_table and must be a whole
 *          word, so `R` does not match `RESET`. It may be followed by white space, `?` or `=`.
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
            if (next == '\0' || isspace((unsigned char)next) || next == '?' || next == '=') {
                cmd->type = cmd_table[i].type;
                ptr += cmd_table[i].len; // Jump past command

                // Skip spaces to point at arguments
                while (*ptr && isspace((unsigned char)*ptr)) ptr++;

				size_t param_len = strcspn(ptr, "\n\r"); // Get the size of the string, up to the \n \r

				if (param_len > sizeof(cmd->raw_params) - 1) {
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
 * @brief   Carries out one received command and sends the response on the serial port.
 *
 * @param[in]     cmd    The command to handle.
 * @param[in,out] p_cmd  The parsed command; `raw_params` is tokenised in place by some commands.
 *
 * @details Implemented: `BNUM`, `SERI`, `SNUM`, `?` (INFO), `ECHO`, `VERS`, `CON` (debug print),
 *          `R`, `S`, `INTV`, `SEND`, `SMODE`, `ADDR`, `OPEN`, `CLOSE`, `FORM`, `UNIT`.
 *          The remaining commands are recognised and ignored.
 *          Every access to #sensor_one takes #sensor_mutex, and the mutex is released on every path.
 *
 * @note    Changes of mode or interval wake the sender thread through #sensor_cond.
 */
void handle_command(CommandType cmd, ParsedCommand *p_cmd) {

	 switch (cmd) {
        case CMD_BNUM:
			safe_serial_write(serial_fd, "PTB330 Batch Numbers:\n\tSensor: %s\n\t%s %s\n\t%s %s\n\t%s %s\r\n",
									sensor_one->batch_num,
									"Module 1:", sensor_one->module_one.batch_num,
									"Module 2:", sensor_one->module_two.batch_num,
									"Module 3:", sensor_one->module_three.batch_num);
			break;
        case CMD_SERI: {
				if (p_cmd->raw_params[0] != '\0') { // changes required.
    				// Tokenize the parameters (works for "9600 o 1" or "o", or any order of params)
    				char *saveptr;
    				char *token = strtok_r(p_cmd->raw_params, " ", &saveptr);
					while (token != NULL) {
    					size_t len = strlen(token);

					    if (len == 1) {
        					// Handle all single-character parameters
        					unsigned char c = (unsigned char)token[0];

        					if (isalpha(c)) {
            					char p = toupper(c);
            					// Vaisala Parity: N=None, E=Even, O=Odd
            					if (p == 'N' || p == 'E' || p == 'O') {
                					pthread_mutex_lock(&sensor_mutex);
                                    sensor_one->parity = (unsigned char)p;
                                    pthread_mutex_unlock(&sensor_mutex);
            					}
        					} else if (c == '7' || c == '8') {
            					pthread_mutex_lock(&sensor_mutex);	
                                sensor_one->data_f = c - '0';
                                pthread_mutex_unlock(&sensor_mutex);
        					} else if (c == '1' || c == '2') {
            					pthread_mutex_lock(&sensor_mutex);
                                sensor_one->stop_b = c - '0';
                                pthread_mutex_unlock(&sensor_mutex);
        					} else safe_console_error("Incorrect serial communications change request.\r\n");
    					} else if (len >= 3 && isdigit((unsigned char)token[0])) {
        					// Handle Baud rate
        					uint32_t b = (uint32_t)atoi(token);
        					for (int t = 0; t < 12; t++) {
            					if (b == baud_table[t].baud_num) {
                				    pthread_mutex_lock(&sensor_mutex);
                                    sensor_one->baud = t;
                                    pthread_mutex_unlock(&sensor_mutex);
                				break; // Exit loop once match is found
            					}
        					}
	    				} else safe_console_error("Incorrect serial communications change request.\r\n");
    					token = strtok_r(NULL, " ", &saveptr);
					}
				}
				pthread_mutex_lock(&sensor_mutex);
				BaudRateCode cur_baud = sensor_one->baud; // Copy under the lock, print after releasing it.
				char cur_parity = (char)sensor_one->parity;
				int cur_data = (int)sensor_one->data_f;
				int cur_stop = (int)sensor_one->stop_b;
				pthread_mutex_unlock(&sensor_mutex);
				safe_serial_write(serial_fd, "Baud P D S\t: %d %c %d %d\n",
								baud_table[cur_baud].baud_num,
								cur_parity,
								cur_data,
								cur_stop);
			break;
			}
        case CMD_SNUM:
			safe_serial_write(serial_fd, "PTB330 Serial Numbers:\n\tSensor: %s\n\t%s %s\n\t%s %s\n\t%s %s\r\n",
									sensor_one->serial_number,
									"Module 1:", sensor_one->module_one.serial_number,
									"Module 2:", sensor_one->module_two.serial_number,
									"Module 3:", sensor_one->module_three.serial_number);
            break;
		case CMD_ERRS:
			break;
		case CMD_HELP:
			break;
		case CMD_LOCK:
			break;
		case CMD_INFO: {
			char current_time[20];
			char current_date[MAX_DATE_STR];
			time_t now = time(NULL);
			struct tm now_tm;
			localtime_r(&now, &now_tm); // Re-entrant: build_dynamic_output() also asks for the time.
			strftime(current_time, sizeof(current_time), "%H:%M:%S", &now_tm);
			strftime(current_date, sizeof(current_date), "%Y-%m-%d", &now_tm);
            ptb330_sensor local_sensor;
            pthread_mutex_lock(&sensor_mutex);
            local_sensor = *sensor_one;
            pthread_mutex_unlock(&sensor_mutex);   

			safe_serial_write(serial_fd, "\nPTB330 / %s\nSerial number\t: %s\n"
									"Batch number\t: %s\n"
									"Output format\t: %s\n"
									"Adjust. date\t: %s\n"
									"Adjust. info\t: %s\n"
									"Date\t\t: %s\n"
									"Time\t\t: %s\n"
									"Start mode\t: STOP\n"
									"Baud P D S\t: %d %c %d %d\n"
									"Output interval\t: %d %s\n"
									"Address\t\t: %hhu\n"
									"Echo\t\t: %hhu\n"
									"Module 1\t: BARO-1\n"
									"Module 2\t: BARO-1\n"
									"Module 3\t: BARO-1\n"
									"Module 4\t: EMPTY\r\n",
								local_sensor.software_version,
								local_sensor.serial_number,
								local_sensor.batch_num,
								local_sensor.format_string,
								local_sensor.date_string,
								"VAISALA",
								current_date,
								current_time,
								baud_table[local_sensor.baud].baud_num,
								local_sensor.parity,
								(int)local_sensor.data_f,
								(int)local_sensor.stop_b,
								(local_sensor.intv_data.interval / local_sensor.intv_data.multiplier),
								local_sensor.intv_data.interval_units,
								local_sensor.address,
								local_sensor.echo_enabled ? 1 : 0);
			break;
		}
		case CMD_ECHO:
			if (p_cmd->raw_params[0] != '\0') {
    			char *saveptr;
    			char *token = strtok_r(p_cmd->raw_params, " \r\n", &saveptr);
				if (token != NULL) {
					char *ptr = token; // Temp pointer so we can walk through the string with toupper().
					for (; *ptr; ++ptr) *ptr = toupper((unsigned char)*ptr); // Uppercase all the strings!
					if (strncmp(token, "OFF", 3) == 0) {
                        pthread_mutex_lock(&sensor_mutex);
                        sensor_one->echo_enabled = false;
                        pthread_mutex_unlock(&sensor_mutex);
					} else if (strncmp(token, "ON", 2) == 0) {
						pthread_mutex_lock(&sensor_mutex);
                        sensor_one->echo_enabled = true;
                        pthread_mutex_unlock(&sensor_mutex);
					}
				}
			}
            pthread_mutex_lock(&sensor_mutex);
			safe_serial_write(serial_fd, "Echo\t: %s\r\n", sensor_one->echo_enabled ? "ON" : "OFF");
            pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_RESET:
			break;
		case CMD_VERS:
            pthread_mutex_lock(&sensor_mutex);
			safe_serial_write(serial_fd, "PTB330 / %s\r\n", sensor_one->software_version );
            pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_MODS:
			break;
		case CMD_CON:
			DEBUG_PRINT("CON Command Received with these params: %s\n", p_cmd->raw_params);
			break;
		case CMD_R:
			pthread_mutex_lock(&sensor_mutex);
            sensor_one->mode = SMODE_RUN;
			pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
            pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_S:
			pthread_mutex_lock(&sensor_mutex);
            sensor_one->mode = SMODE_STOP;
			pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
            pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_INTV: {
    		int val = 0;
    		char unit_str[MAX_INTV_STR] = {0};
    		long multiplier = 1;

    		// sscanf skips leading spaces automatically.
		    // %d grabs the number, %15s grabs the following word.
    		int found = sscanf(p_cmd->raw_params, "%d %15s", &val, unit_str);

    		if (found >= 1) {
        		// Handle the value limit (0-255 per Vaisala spec)
        		if (val < 0) val = 0;
        		if (val > 255) val = 255;

        		if (found == 2) {
            		// Check the unit (yyy)
            		char unit = tolower((unsigned char)unit_str[0]);
            		switch (unit) {
                		case 's':
							multiplier = 1;
							pthread_mutex_lock(&sensor_mutex);
                            sensor_one->intv_data.interval_units[0] = 's';
							sensor_one->intv_data.interval_units[1] = '\0'; // manually terminate
							pthread_mutex_unlock(&sensor_mutex);
                            break;
                		case 'm':
							multiplier = SECONDS_IN_MIN;
                            pthread_mutex_lock(&sensor_mutex);
							sensor_one->intv_data.interval_units[0] = 'm';
							sensor_one->intv_data.interval_units[1] = 'i';
							sensor_one->intv_data.interval_units[2] = 'n';
							sensor_one->intv_data.interval_units[3] = '\0'; // manually terminate
							pthread_mutex_unlock(&sensor_mutex);
                            break;
                		case 'h':
							multiplier = SECONDS_IN_HOUR;
							pthread_mutex_lock(&sensor_mutex);
                            sensor_one->intv_data.interval_units[0] = 'h';
							sensor_one->intv_data.interval_units[1] = '\0'; // manually terminate
							pthread_mutex_unlock(&sensor_mutex);
                            break;
                		case 'd':
							multiplier = SECONDS_IN_DAY;
                            pthread_mutex_lock(&sensor_mutex);
							sensor_one->intv_data.interval_units[0] = 'd';
							sensor_one->intv_data.interval_units[1] = '\0'; // manually terminate
							pthread_mutex_unlock(&sensor_mutex);
                            break;
                		default:
							multiplier = 1;
                            pthread_mutex_lock(&sensor_mutex);
							sensor_one->intv_data.interval_units[0] = 's';
							sensor_one->intv_data.interval_units[1] = '\0'; // manually terminate
							pthread_mutex_unlock(&sensor_mutex);
                            break; // Default to seconds
            		}
        		} else {
            		// If only 'xxx' was provided without 'yyy', Vaisala defaults to seconds
            		multiplier = 1;
                    pthread_mutex_lock(&sensor_mutex);
					sensor_one->intv_data.interval_units[0] = 's';
					sensor_one->intv_data.interval_units[1] = '\0'; // manually terminate
        		    pthread_mutex_unlock(&sensor_mutex);
                }

        		// Update the sensor state
                pthread_mutex_lock(&sensor_mutex);
        		sensor_one->intv_data.interval = (long)val * multiplier;
				sensor_one->intv_data.multiplier = multiplier;
				safe_serial_write(serial_fd, "Output interval %d %s\r\n", val, sensor_one->intv_data.interval_units);
                pthread_mutex_unlock(&sensor_mutex);
    		}
			pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
    		break;
		}
		case CMD_SEND: {
        	char *line = get_next_line_copy(file_ptr, &file_mutex);

        	if (line) {
		        ParsedMessage local_msg;  // LOCAL
				parse_message(line, &local_msg);
				process_and_send(&local_msg);
				fflush(NULL);
            	free(line); // caller of get_next_line_copy() must free resource.
				line = NULL;
        	}
			break;
		}
		case CMD_SMODE: {
			char *saveptr;
			char *token = strtok_r(p_cmd->raw_params, " ", &saveptr);
			if (token != NULL) {
				if (strncmp(token, "STOP", 4) == 0) {
                    pthread_mutex_lock(&sensor_mutex);
					sensor_one->mode = SMODE_STOP;
                    pthread_mutex_unlock(&sensor_mutex);
				} else if (strncmp(token, "POLL", 4) == 0) {
					pthread_mutex_lock(&sensor_mutex);
                    sensor_one->mode = SMODE_POLL;
                    pthread_mutex_unlock(&sensor_mutex);
				} else if (strncmp(token, "RUN", 3) == 0) {
					pthread_mutex_lock(&sensor_mutex);
                    sensor_one->mode = SMODE_RUN;
                    pthread_mutex_unlock(&sensor_mutex);
				} else if (strncmp(token, "SEND", 4) == 0) {
					pthread_mutex_lock(&sensor_mutex);
                    sensor_one->mode = SMODE_SEND;
                    pthread_mutex_unlock(&sensor_mutex);
				} else {
				}
			}
			pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
			break;
		}
		case CMD_SDELAY:
            break;
		case CMD_ADDR:
			if (p_cmd->raw_params[0] != '\0') {
				uint8_t new_address = (uint8_t)atoi(p_cmd->raw_params);
                pthread_mutex_lock(&sensor_mutex);
				sensor_one->address = new_address;
				safe_serial_write(serial_fd, "Address : 2 ?  %hhu\r\n",sensor_one->address);
                pthread_mutex_unlock(&sensor_mutex);
			} else {
                pthread_mutex_lock(&sensor_mutex);
				safe_serial_write(serial_fd, "Address : 2 ?  %hhu\r\n",sensor_one->address);
                pthread_mutex_unlock(&sensor_mutex);
			}
			break;
		case CMD_OPEN:
            pthread_mutex_lock(&sensor_mutex);
			if (p_cmd->raw_params[0] != '\0') {
				uint8_t req_address = (uint8_t)atoi(p_cmd->raw_params);
				if (sensor_one->mode == SMODE_POLL && sensor_one->address == req_address) {
					sensor_one->mode = SMODE_STOP;
					safe_serial_write(serial_fd, "PTB330: %hhu line opened for operator commands\r\n", sensor_one->address);
					pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
				}
			} else {
				safe_console_error("%s: %s\n", program_name, "Open command received without an address");
			}
            pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_CLOSE:
            pthread_mutex_lock(&sensor_mutex);
			if (sensor_one->mode == SMODE_STOP) {
				sensor_one->mode = SMODE_POLL;
				safe_serial_write(serial_fd, "line closed\r\n");
				pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
			}
            pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_SCOM:
			break;
		case CMD_TQFE:
			break;
		case CMD_DPMAX:
			break;
		case CMD_HHCP:
			break;
		case CMD_HQFE:
			break;
		case CMD_HQNH:
			break;
		case CMD_PSTAB:
			break;
		case CMD_AVRG:
			break;
		case CMD_FORM:
            pthread_mutex_lock(&sensor_mutex);
			if (p_cmd->raw_params[0] == '\0') {
				safe_serial_write(serial_fd, "Output format : %s\r\n", sensor_one->format_string);
			} else if (p_cmd->raw_params[0] == '?') {
				if (p_cmd->raw_params[1] == '\0') {
					safe_serial_write(serial_fd, "Output format : %s\r\n", sensor_one->format_string);
				} else if (p_cmd->raw_params[1] == '?') {
					safe_serial_write(serial_fd, "P P3H P1 P2 P3 DP12 DP13 DP23 HCP QFE QNH TP1 TP2 TP3 A3H\n"
												 "Additional parameters\n"
												 "#T, #R, #N, #RN, Un, n.n, CS2, CS4, CSX, SN, ERR, PSTAB, ADDR, DATE, TIME\r\n");
				} else 	{
				      safe_console_error("Invalid Command Format: %s\n", strerror(errno));
				}
			} else {
                strncpy(sensor_one->format_string, p_cmd->raw_params, MAX_FORM_STR - 1); // Copy the param string to the sensor, error handling?
				sensor_one->format_string[MAX_FORM_STR - 1] = '\0';
				parse_form_string(p_cmd->raw_params); // This is going to go through the remaing string after FORM, and build the compiled_form[] fields.
				}
            pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_TIME:
			break;
		case CMD_DATE:
			break;
		case CMD_UNIT:
            pthread_mutex_lock(&sensor_mutex);
			// Parse up to two tokens: "UNIT Pa" or "UNIT P mmHg"
		    char *sptr;
    		char *first = strtok_r(p_cmd->raw_params, " \t\r\n", &sptr);
    		char *second = strtok_r(NULL, " \t\r\n", &sptr);

    		if (!first || first[0] == '\0' || first[0] == '?') {
        		// Query current unit setting
        		safe_serial_write(serial_fd, "Unit: %s\r\n", get_unit_str(sensor_one->units));
        		pthread_mutex_unlock(&sensor_mutex);
        		break;
    		}

			PTB330_Unit new_unit = UNIT_HPA; // default

			if (!second) {
		        // Single argument: "UNIT Pa" - set global default
		        // Find matching unit in table
        		for (size_t j = 0; j < sizeof(unit_table)/sizeof(UnitConversion); j++) {
            		if (strcasecmp(first, unit_table[j].label) == 0) {
                		new_unit = unit_table[j].unit;
                		break;
            		}
        		}
		        sensor_one->units = new_unit;
        		safe_serial_write(serial_fd, "Unit: %s\r\n", get_unit_str(sensor_one->units));
    		} else {
     			// Two arguments: "UNIT P mmHg" - variable-specific (store for later)
		        // Find matching unit in table
        		for (size_t j = 0; j < sizeof(unit_table)/sizeof(UnitConversion); j++) {
            		if (strcasecmp(second, unit_table[j].label) == 0) {
                		new_unit = unit_table[j].unit;
                		break;
            		}
        		}
			    // TODO: Implement per-variable unit storage
		        sensor_one->units = new_unit;
        		safe_serial_write(serial_fd, "Unit: %s\r\n", get_unit_str(sensor_one->units));
            }
			pthread_mutex_unlock(&sensor_mutex);
            break;
		case CMD_DSEL:
			break;
		case CMD_DELETE:
			break;
		case CMD_UNDELETE:
			break;
		case CMD_DIR:
			break;
		case CMD_PLAY:
			break;
		case CMD_CDATE:
			break;
		case CMD_LCP1:
			break;
		case CMD_LCP2:
			break;
		case CMD_LCP3:
			break;
		case CMD_MPCP1:
			break;
		case CMD_MPCP2:
			break;
		case CMD_MPCP3:
			break;
		case CMD_CTEXT:
			break;
		case CMD_AMODE:
			break;
		case CMD_ASEL:
			break;
		case CMD_ACAL:
			break;
		case CMD_AERR:
			break;
		case CMD_ATEST:
			break;
		case CMD_RSEL:
			break;
		case CMD_RTEST:
			break;
		case CMD_ICAOQNH:
			break;
		case CMD_INVALID_CRC:
			safe_console_error("%s: Invalid CRC: %s\n", program_name, strerror(errno));
            break;
		case CMD_INVALID_ID:
			safe_console_error("%s: Failed to open file: %s\n", program_name, strerror(errno));
			break;
		case CMD_INVALID_FORMAT:
			safe_console_error("%s: Invalid Command Format: %s\n", program_name, strerror(errno));
			break;
		case CMD_UNKNOWN:
			safe_console_error("%s: Unknown or Bad Command:\n", program_name);
			break;
        default:
			safe_console_error("%s: Unknown or Bad Command:\n", program_name);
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

    // Now safely wake any threads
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
 * @details Collects characters until a CR or LF, then calls parse_command() and handle_command().
 *          A line longer than #MAX_CMD_LENGTH is discarded. Sleeps #CPU_WAIT_USEC when the port has
 *          no data, and 0.1 s after a read error other than "try again".
 *
 * @note    The echo setting is stored by the ECHO command but received characters are not echoed.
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

					//pthread_mutex_lock(&sensor_mutex);   // <--- LOCK HERE
		    		handle_command(cmd_type, &local_cmd); // handle received command here.
                    //pthread_mutex_unlock(&sensor_mutex); // <--- UNLOCK HERE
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
        } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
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
 * @brief   Sender thread: transmits data continuously while the sensor is in RUN mode.
 *
 * @param[in] arg  Unused.
 *
 * @return  NULL when #terminate is set.
 *
 * @details In #SMODE_RUN it waits up to `intv_data.interval` seconds on #sensor_cond; in any other
 *          mode it waits with no timeout. When woken it asks ptb330_is_ready_to_send() whether
 *          the interval has elapsed, and if so reads the next data line and sends it. Mode and
 *          interval changes wake it early. Before every wait it re-checks #terminate while holding
 *          #sensor_mutex so a shutdown request is not missed. The serial and file I/O happen
 *          without the mutex held.
 */
void* sender_thread(void* arg) {
    (void)arg;
    struct timespec ts;
	bool should_send = false;
	int interval = 0;

    while (!atomic_load(&terminate)) {
        pthread_mutex_lock(&sensor_mutex);

        // A shutdown requested before we got the lock must not be slept through.
        if (atomic_load(&terminate)) {
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

		// Determine if we should wait for a specific time or indefinitely
        if (sensor_one != NULL && sensor_one->mode == SMODE_RUN) {
			interval = sensor_one->intv_data.interval;
            // Calculate absolute time: Last Send Time + Interval
            // Use current REALTIME + (Interval - Time Since Last Send)
            clock_gettime(CLOCK_MONOTONIC, &ts);
            // Add the continuous interval (in seconds) to the current time
            ts.tv_sec += interval;
            // Wait until that specific second arrives OR a signal interrupts us
            pthread_cond_timedwait(&sensor_cond, &sensor_mutex, &ts);
        } else {
            // If in Polling/Stop Mode, wait indefinitely for a signal from the receiver
            pthread_cond_wait(&sensor_cond, &sensor_mutex);
        }

        if (atomic_load(&terminate)) {
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

        // is_ready_to_send() handles the interval and timing logic internally, and checks if the sensor is Pollling or Continuous.
        should_send = (sensor_one != NULL && ptb330_is_ready_to_send(sensor_one));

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

            // Update timestamp with lock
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
 * @note    An invalid `argv[2]` silently falls back to #SERIAL_PORT. Signals are blocked before the
 *          threads are created so only the signal thread receives them. pthread_create() returns its
 *          error code rather than setting errno, so the code is what is reported.
 */
int main(int argc, char *argv[]) {

    if (argc < 2) {
        safe_console_error("Usage: %s <file_path> <serial_device> <baud_rate> <RS422|RS485>\n", argv[0]);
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

	if (init_ptb330_sensor(&sensor_one) != 0) {
        safe_console_error("Failed to initialize sensor_one\n");
	  	cleanup_and_exit(1);
    }
    // define a signal handler, to capture kill signals and instead set our atomic_bool 'terminate' to true,
    // allowing our c program, to close its loop, join threads, and close our serial device.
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

	// create the signal thread
	int rc = pthread_create(&sig_thread, NULL, signal_thread, NULL);
	if (rc != 0) {
        safe_console_error("Failed to create signal thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);          // <- symmetrical, but not required
		cleanup_and_exit(1);
	} else sig_thread_created = true;

    rc = pthread_create(&recv_thread, NULL, receiver_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create receiver thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);          // <- needed becuase sig_thread is running.
		cleanup_and_exit(1);
    } else recv_thread_created = true;

    rc = pthread_create(&send_thread, NULL, sender_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create sender thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);          // <- needed because recv_thread is running (cleanup_and_exit() joins it)
		cleanup_and_exit(1);
    } else send_thread_created = true;

    safe_console_print("Press 'ctrl-c' to quit.\n");
	pthread_join(sig_thread, NULL);
	sig_thread_created = false;
    safe_console_print("\rProgram %s terminated.\n", program_name);
	cleanup_and_exit(0);
	return 0; // We won't get here, but it quiets verbose warnings on a no return value.
}
