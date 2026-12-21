/**
 * @file     btd300.c
 * @author   Bruce Dearing
 * @date     21/12/2026
 * @version  1.1
 * @brief    Emulates a Biral BTD-300 Thunderstorm Detector over RS-422/RS-485.
 *
 * Sets up a serial connection with three threads:
 *  - Receiver thread: parses and responds to incoming commands.
 *  - Sender thread: periodically transmits lightning/warning data when in RUN mode.
 *  - Signal thread: waits for SIGINT/SIGTERM/SIGQUIT and shuts the program down.
 *
 * Implemented commands (per Biral BTD protocol):
 *  - RUN      - Start normal sampling mode.
 *  - STOP     - Stop sampling, enter idle mode.
 *  - SN?      - Request serial number.
 *  - SITE?    - Request the site (sensor) address.
 *  - DIST?    - Request distance limits.
 *  - DISTDEF  - Reset distance limits to the FAA defaults.
 *  - DISTx,yyyy - Set distance limit x (0=overhead, 1=vicinity, 2=near distant, 3=far distant) to yyyy decametres.
 *  - R?       - Recognised, but the self-test message is not implemented (console message only).
 *
 * Commands listed in the Biral manual that are not implemented: PV?, RTC?, LOCAL?, LEVEL?, RELAY?, HYST?, W?, DOSITE, RST.
 *
 * Output format (DATA message transmitted every 2 seconds):
 * @code
 * DATA:,ID,DDMMYY,HHMMSS,A,B,CC,DDDDD,flash1,flash2,flash3,flash4
 * @endcode
 *  - ID    - Sensor identification (01-99).
 *  - A     - Number of flashes detected (0-4).
 *  - B     - Warning indicator (0=None, 1=Warning, 2=Alert, 3=Severe).
 *  - CC    - Warning flags (corona, charged precipitation, lightning proximity).
 *  - DDDDD - Self-test flags (antenna status, faults).
 *  - Each flash: DDMMYY,HHMMSS,CCC,XXXXX,XXX (time, centisec, distance decametres, bearing degrees).
 *
 * Warning levels:
 *  - 0 - No warning: no thunderstorm activity.
 *  - 1 - Warning: charged precipitation or distant flash (10-30 NM).
 *  - 2 - Alert: strong electric field or vicinity flash (5-10 NM).
 *  - 3 - Severe Alert: overhead flash (\<5 NM).
 *
 * Usage:
 *  - `btd300 \<file_path\> \<serial_port_location\> \<baud_rate\> \<RS422|RS485|RS232\>`
 *  - `btd300 \<file_path\>` (the serial port, baud rate and mode default to /dev/ttyUSB0, B9600 and RS485).
 *  - `btd300 <(socat - TCP:lightningdata.com:8080,forever,interval=10) \<serial_port_location\> \<baud_rate\> \<RS422|RS485\>`
 *    when external data is used.
 *  - The serial port must match the pattern checked by is_valid_tty() (see serial_utils.c).
 *
 * Sensor:   Biral BTD-300 Thunderstorm Detector
 *  - Standalone lightning detection and thunderstorm warning system.
 *  - Technology: quasi-electrostatic field sensing (1-47 Hz).
 *  - Detection range: 0-83 km (0-45 nautical miles).
 *  - Flash types: Cloud-to-ground (CG), intra-cloud (IC), cloud-to-cloud (CC).
 *  - Detection efficiency: >95% for single flash, 99% for 2+ flashes within 56 km.
 *  - Range accuracy: +/-3 NM (0-10 NM), +/-5.5 NM (10-45 NM).
 *  - False alarm rate: \<2%.
 *  - Additional sensing: charged precipitation, strong electric field detection.
 *  - Corona initiator spikes for overhead thunderstorm development warning.
 *  - Optional direction finder module (bearing to nearest degree).
 *  - Update period: 2 seconds. Maximum flash rate: 120 flashes per minute.
 *  - Operating temperature: -55 to +60 degrees C.
 *  - Output: RS-422 (default) or Ethernet. Default baud rate: 9600.
 *  - Optional relay outputs (3x) for warning/alert/severe alert.
 *
 * Mods:
 *  - 21/12/2026 v1.1 terminate is now atomic_bool (kill_flag removed, it was never read); sender re-checks
 *    terminate under the lock; receiver handles EINTR and backs off on read errors; parse_message no longer
 *    reads uninitialised date/time buffers; pthread_create errors report strerror(rc); Doxygen comments.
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
#include "serial_utils.h"
#include "console_utils.h"
#include "file_utils.h"
#include "btd300_utils.h"

#define SERIAL_PORT "/dev/ttyUSB0"   ///< Default serial port, main has logic to take arguments for a new location.
#define BAUD_RATE   B9600	     ///< Default baud rate, main has logic to take arguments for a new baud rate.
#define MAX_LINE_LENGTH 1024 ///< Maximum length of a data line.
#define MAX_CMD_LENGTH 256   ///< Maximum length of a received command line.
#define MAX_MSG_LENGTH 512   ///< Maximum length of an outgoing message.
#define CPU_WAIT_USEC 10000  ///< Receiver idle sleep, avoids a busy loop when no data is waiting.

/// @cond INTERNAL
#define DEBUG_MODE // Comment this line out to disable all debug prints

#ifdef DEBUG_MODE
    #define DEBUG_PRINT(fmt, ...) printf("DEBUG: " fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(fmt, ...) // Becomes empty space during compilation
#endif
/// @endcond


FILE *file_ptr = NULL; ///< Global file pointer to the data file.
char *file_path = NULL; ///< Path to the data file.

// Shared state
atomic_bool terminate = false; ///< Set to true to ask every thread to finish.

int serial_fd = -1;                    ///< File descriptor of the open serial port.
const char *program_name = "unknown";  ///< argv[0], used in console error messages.

/// The emulated sensor. Allocated by init_BTD300_sensor(), freed in cleanup_and_exit().
BTD300_sensor *sensor_one = NULL;

// Synchronization primitives
static pthread_mutex_t file_mutex = PTHREAD_MUTEX_INITIALIZER; ///< Protects file_ptr / file access.
static pthread_mutex_t sensor_mutex = PTHREAD_MUTEX_INITIALIZER; ///< Protects sensor_one and its mode.
static pthread_cond_t  sensor_cond; ///< Wakes the sender thread. Initialised in main, so it can use CLOCK_MONOTONIC.

pthread_t recv_thread; ///< Receiver thread handle.
pthread_t send_thread; ///< Sender thread handle.
pthread_t sig_thread;  ///< Signal thread handle.

bool recv_thread_created = false; ///< True once recv_thread has been created.
bool sig_thread_created = false;  ///< True once sig_thread has been created.
bool send_thread_created = false; ///< True once send_thread has been created.

bool sensor_cond_init = false; ///< True once sensor_cond has been initialised.

/**
 * @brief Stops all threads, releases every resource and exits the program.
 *
 * @param[in] exit_code The exit code handed to exit().
 *
 * Sets terminate and wakes the sender thread, joins the receiver, sender and signal threads, destroys the mutexes and
 * condition variable, frees the sensor, closes the serial port and data file, and cleans up the console and serial helpers.
 *
 * @note Does not return.
 */
void cleanup_and_exit(int exit_code) {
	pthread_mutex_lock(&sensor_mutex);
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
 * @brief Tokenizes a comma-delimited data line and populates a ParsedMessage struct.
 *
 * @param[in,out] msg The raw line to parse. It is modified by strtok_r().
 * @param[out] p_message The struct that receives the parsed values. It is zeroed first.
 *
 * The line has the format:
 * @code
 * DATA:,01,131125,142809,0,0,00,OOOOO,000000,000000,000,00000,000,...(4 flash groups)
 * @endcode
 * Flash groups are only read for as many flashes as number_of_flashes (capped at MAX_FLASHES) reports, as the rest of the line is zeros.
 *
 * @note Date and time buffers start as "000000", so a line with missing fields yields a defined epoch instead of reading uninitialised memory.
 */
void parse_message(char *msg, ParsedMessage *p_message) {
	memset(p_message, 0, sizeof(ParsedMessage)); // zero out the ParsedMessage struct.
	char *saveptr; // Our place keeper in the msg string.
	char *token; // Where we temporarily store each token.
	char temp_date_holder[DATE_STRING] = "000000"; // Initialised, a short line must not leave these uninitialised.
	char temp_time_holder[TIME_STRING] = "000000";
	// These are pulled from a text file in this format:
	// DATA:,01,131125,142809,0,0,00,OOOOO,000000,000000,000,00000,000,000000,000000,000,00000,000,000000,000000,000,00000,000,000000,000000,000,00000,000
	if ((token = strtok_r(msg, ",", &saveptr))) {
        strncpy(p_message->data_header, token, MAX_HEADER_STR - 1); // Capture the message header 'DATA:' ** We could discard this.
        p_message->data_header[MAX_HEADER_STR - 1] = '\0';
    }
   	/// @cond INTERNAL
   	#define NEXT_T strtok_r(NULL, ",", &saveptr) // Small macro to keep the code below cleaner.
   	/// @endcond
   	if ((token = NEXT_T)) p_message->site_id = (uint8_t)atoi(token); // Set site ID.
   	if ((token = NEXT_T)) {
		strncpy(temp_date_holder, token, DATE_STRING - 1);
		temp_date_holder[DATE_STRING - 1] = '\0';
	}
	if ((token = NEXT_T)) {
		strncpy(temp_time_holder, token, TIME_STRING - 1);
		temp_time_holder[TIME_STRING - 1] = '\0';
   	}
	// HANDLE EPOCH CONVERSION
	p_message->original_epoch = parse_to_epoch(temp_date_holder, temp_time_holder);
	if ((token = NEXT_T)) {
        uint8_t flashes = (uint8_t)atoi(token); // Number of Flashes in the message string.	
        p_message->number_of_flashes = (uint8_t)(flashes > MAX_FLASHES ? MAX_FLASHES : flashes);
    }
    if ((token = NEXT_T)) p_message->warning_indicator = (uint8_t)atoi(token); // Warning Indicator.
   	if ((token = NEXT_T)) p_message->warning_flags = (uint8_t)atoi(token); // Warning Indicator.
	if ((token = NEXT_T)) {
		strncpy(p_message->self_test_flags, token, MAX_SELF_TEST_FLAG - 1); // Set the Self Test Flags.
		p_message->self_test_flags[MAX_SELF_TEST_FLAG - 1] = '\0';
	}

	if (p_message->number_of_flashes != 0) { // The rest of the string is all zeros, if the number of flashes is zero.
		// FLASH ONE
	   	if ((token = NEXT_T)) {
			strncpy(temp_date_holder, token, DATE_STRING - 1);
			temp_date_holder[DATE_STRING - 1] = '\0';
		}
		if ((token = NEXT_T)) {
			strncpy(temp_time_holder, token, TIME_STRING - 1);
			temp_time_holder[TIME_STRING - 1] = '\0';
	   	}
		p_message->flash_epoch_array[0] = parse_to_epoch(temp_date_holder, temp_time_holder);
		if ((token = NEXT_T)) p_message->time_since_flash_one = (uint8_t)atoi(token); // # of 10 millisecond intervals since Flash one.
	   	if ((token = NEXT_T)) p_message->distance_of_flash_one = (uint16_t)atoi(token); // Distance of Flash one.
	   	if ((token = NEXT_T)) p_message->direction_of_flash_one = (uint16_t)atoi(token); // Direction of Flash one.

		if (p_message->number_of_flashes < 2) goto end_flashes; // Jump to the end if the rest of the string is zeros.
		// FLASH TWO
	   	if ((token = NEXT_T)) {
			strncpy(temp_date_holder, token, DATE_STRING - 1);
			temp_date_holder[DATE_STRING - 1] = '\0';
		}
		if ((token = NEXT_T)) {
			strncpy(temp_time_holder, token, TIME_STRING - 1);
			temp_time_holder[TIME_STRING - 1] = '\0';
		}
		p_message->flash_epoch_array[1] = parse_to_epoch(temp_date_holder, temp_time_holder);
	   	if ((token = NEXT_T)) p_message->time_since_flash_two = (uint8_t)atoi(token); // # of 10 millisecond intervals since Flash two.
	   	if ((token = NEXT_T)) p_message->distance_of_flash_two = (uint16_t)atoi(token); // Distance of Flash two.
	   	if ((token = NEXT_T)) p_message->direction_of_flash_two = (uint16_t)atoi(token); // Direction of Flash two.

		if (p_message->number_of_flashes < 3) goto end_flashes; // Jump to the end if the rest of the string is zeros.
		// FLASH THREE
   		if ((token = NEXT_T)) {
			strncpy(temp_date_holder, token, DATE_STRING - 1);
			temp_date_holder[DATE_STRING - 1] = '\0';
		}
		if ((token = NEXT_T)) {
			strncpy(temp_time_holder, token, TIME_STRING - 1);
			temp_time_holder[TIME_STRING - 1] = '\0';
		}
		p_message->flash_epoch_array[2] = parse_to_epoch(temp_date_holder, temp_time_holder);
   		if ((token = NEXT_T)) p_message->time_since_flash_three = (uint8_t)atoi(token); // # of 10 millisecond intervals since Flash three.
   		if ((token = NEXT_T)) p_message->distance_of_flash_three = (uint16_t)atoi(token); // Distance of Flash three.
   		if ((token = NEXT_T)) p_message->direction_of_flash_three = (uint16_t)atoi(token); // Direction of Flash three.

		if (p_message->number_of_flashes < 4) goto end_flashes; // Jump to the end if the rest of the string is zeros.
		// FLASH FOUR
	   	if ((token = NEXT_T)) {
			strncpy(temp_date_holder, token, DATE_STRING - 1);
			temp_date_holder[DATE_STRING - 1] = '\0';
		}
		if ((token = NEXT_T)) {
			strncpy(temp_time_holder, token, TIME_STRING - 1);
			temp_time_holder[TIME_STRING - 1] = '\0';
		}
		p_message->flash_epoch_array[3] = parse_to_epoch(temp_date_holder, temp_time_holder);
		if ((token = NEXT_T)) p_message->time_since_flash_four = (uint8_t)atoi(token); // # of 10 millisecond intervals since Flash four.
	   	if ((token = NEXT_T)) p_message->distance_of_flash_four = (uint16_t)atoi(token); // Distance of Flash four.
	   	if ((token = NEXT_T)) p_message->direction_of_flash_four = (uint16_t)atoi(token); // Direction of Flash four.
	}
	end_flashes: ;
	#undef NEXT_T
}

/**
 * @brief Formats a parsed message with the current date and time, and writes it to the serial port.
 *
 * @param[in] msg The parsed data line. If NULL, nothing is sent.
 *
 * The message and each flash time are re-stamped relative to the current UTC time, keeping the original gaps between the flashes.
 *
 * @pre The serial port is open and msg has been filled in by parse_message().
 */
void process_and_send(ParsedMessage *msg) {
	if (msg == NULL) return;
	char current_date_string[DATE_STRING] = {0};
	char current_time_string[TIME_STRING] = {0};
	char flash_time_array[MAX_FLASHES][TIME_STRING] = {"000000","000000","000000","000000"};
	char flash_date_array[MAX_FLASHES][DATE_STRING] = {"000000","000000","000000","000000"};

	time_t now;
	time(&now);
	epoch_to_date(now, current_date_string); // Set our current date string DDMMYY.
	epoch_to_time(now, current_time_string); // Set our current time string HHMMSS.

	// Update the date and time from the data file, to match current date and time, while maintaining the delta between flash times, and the orignal time.
	for (int i = 0; i < msg->number_of_flashes; i++) {
		epoch_to_date((now - (msg->original_epoch - msg->flash_epoch_array[i])), flash_date_array[i]);  // Updates the date to current UTC date
		epoch_to_time((now - (msg->original_epoch - msg->flash_epoch_array[i])), flash_time_array[i]);  // Updates the time to current UTC time
	}

	// DATA:,01,131125,142809,0,0,00,OOOOO,000000,000000,000,00000,000,000000,000000,000,00000,000,000000,000000,000,00000,000,000000,000000,000,00000,000
	safe_serial_write(serial_fd, "%s,%02hhu,%s,%s,%hhu,%hhu,%02hhu,%s,"
								 "%s,%s,%03hhu,%05hu,%03hu," 		// Flash 1
								 "%s,%s,%03hhu,%05hu,%03hu," 		// Flash 2
								 "%s,%s,%03hhu,%05hu,%03hu," 		// Flash 3
								 "%s,%s,%03hhu,%05hu,%03hu\r\n", 	// Flash 4
									msg->data_header, 				// DATA:
									msg->site_id, 					// Site ID
									current_date_string,			// Current Date
									current_time_string,			// Current Time
									msg->number_of_flashes,			// The number of flashes on this line 0-4.
									msg->warning_indicator,			// 0, 1, 2 or 3.
									msg->warning_flags,				// Warning Flags if any
									msg->self_test_flags,			// Self Test flags
									flash_date_array[0],		 	// Updated date of Flash 1
									flash_time_array[0],			// Updated time of Flash 1
									msg->time_since_flash_one,		// # of 10 millisecond intervals since Flash 1
									msg->distance_of_flash_one,		// Distance in decametres of Flash 1
									msg->direction_of_flash_one,	// Direction in degrees of Flash 1
									flash_date_array[1],		 	// Updated date of Flash 2
									flash_time_array[1],			// Updated time of Flash 2
									msg->time_since_flash_two,		// # of 10 millisecond intervals since Flash 2
									msg->distance_of_flash_two,		// Distance in decametres of Flash 2
									msg->direction_of_flash_two,	// Direction in degrees of Flash 2
									flash_date_array[2],			// Updated date of Flash 3
									flash_time_array[2],			// Updated time of Flash 3
									msg->time_since_flash_three,	// # of 10 millisecond intervals since Flash 3
									msg->distance_of_flash_three,	// Distance in decametres of Flash 3
									msg->direction_of_flash_three,	// Direction in degrees of Flash 3
									flash_date_array[3],			// Updated date of Flash 4
									flash_time_array[3],			// Updated time of Flash 4
									msg->time_since_flash_four,		// # of 10 millisecond intervals since Flash 4
									msg->distance_of_flash_four,	// Distance in decametres of Flash 4
									msg->direction_of_flash_four);	// Direction in degrees of Flash 4
}

/**
 * @brief Translates a received string into a command.
 *
 * @param[in] buf The received command string.
 * @param[out] cmd The ParsedCommand to fill in (type and raw_params).
 * @return The CommandType, or CMD_UNKNOWN if nothing matched or an argument is NULL.
 *
 * Matching is case-insensitive and by prefix against cmd_table, the character after the name must be end of string, a letter, a digit or '?'.
 * Anything after the command name (leading spaces removed) is stored in cmd->raw_params, up to the end of the line.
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
            if (next == '\0' || isalnum((unsigned char)next) || next == '?') { // If the command is terminated, or has additional text. !! Excludes \t \n \r
				cmd->type = cmd_table[i].type;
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
 * @brief Handles one command and sends the response on the serial port.
 *
 * @param[in] cmd The command type to handle.
 * @param[in,out] p_cmd The parsed command, its raw_params are modified by strtok_r() for CMD_DIST.
 *
 * @pre The caller holds sensor_mutex.
 */
void handle_command(CommandType cmd, ParsedCommand *p_cmd) {
	 switch (cmd) {
		case CMD_RUN:
			DEBUG_PRINT("RUN Command Received with these params: %s\n", p_cmd->raw_params);
			if (sensor_one->mode == SMODE_RUN) {
				safe_serial_write(serial_fd, "%s\r\n", "COMMAND NOT ALLOWED");
			} else {
				sensor_one->mode = SMODE_RUN;
				pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
			}
			break;
		case CMD_STOP:
			DEBUG_PRINT("STOP Command Received with these params: %s\n", p_cmd->raw_params);
			if (sensor_one->mode == SMODE_STOP) {
				safe_serial_write(serial_fd, "%s\r\n", "COMMAND NOT ALLOWED");
			} else {
				sensor_one->mode = SMODE_STOP;
				pthread_cond_signal(&sensor_cond); // Wake our sender thread, to check if our mode has changed.
			}
			break;
		case CMD_SITE:
				safe_serial_write(serial_fd, "%hhu\r\n", sensor_one->address);
			break;
		case CMD_SELF_TEST:
			safe_console_error("%s: R? (self test message) is not implemented\n", program_name);
			break;
		case CMD_DIST: {
			DEBUG_PRINT("DIST Command Received with these params: %s\n", p_cmd->raw_params);
			char *saveptr; // Our place keeper in the msg string.
			char *token; // Where we temporarily store each token.
			int distance_id;
			int distance;

			if ((token = strtok_r(p_cmd->raw_params, " \r\n", &saveptr))) {
				if (strncmp(token, "DEF", 3) == 0) { // "DEFDIST" received, reset to FAA defaults.
					if (BTD300_is_ready_to_send(sensor_one)) {
						safe_serial_write(serial_fd, "%s\r\n", "COMMAND NOT ALLOWED");
					} else {
						reset_flash(&sensor_one);
                		safe_serial_write(serial_fd, "%s\r\n", "OK");
					}
				} else if (strncmp(token, "?", 1) == 0) { // "DIST?" Get Distance Limits
					safe_serial_write(serial_fd, "%s,%hu,%hu,%hu,%hu\r\n", "DIST:",
					sensor_one->overhead,
					sensor_one->vicinity,
					sensor_one->near_distant,
					sensor_one->far_distant);
				} else if (sscanf(token, "%d,%d", &distance_id, &distance) == 2) { // Both values successfully extracted
					if (BTD300_is_ready_to_send(sensor_one)) {
                		safe_serial_write(serial_fd, "%s\r\n", "COMMAND NOT ALLOWED");
					} else {
						set_dist(&sensor_one, distance_id, distance);
						safe_serial_write(serial_fd, "%s\r\n", "OK");
					}
				} // TODO: Enter a handler for a bad DIST command parameters.
			} // TODO: Enter a handler for a null token.

			break;
		}
		case CMD_GET_SER:
            safe_serial_write(serial_fd, "%s\r\n", sensor_one->serial_number);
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
 * @brief Waits for SIGINT, SIGTERM or SIGQUIT, then sets terminate and wakes the other threads.
 *
 * @param[in] arg Unused.
 * @return NULL.
 *
 * @note The signals are blocked in main() so that only this thread receives them (via sigwait).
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
 * @brief Reads commands from the serial port, parses them and passes them to handle_command().
 *
 * @param[in] arg Unused.
 * @return NULL.
 *
 * Characters are collected until CR or LF. Over-long lines are discarded. EINTR is retried, and a hard read error backs off for 100 ms.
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

					pthread_mutex_lock(&sensor_mutex);   // <--- LOCK HERE
		    		handle_command(cmd_type, &local_cmd); // handle received command here.
                    pthread_mutex_unlock(&sensor_mutex); // <--- UNLOCK HERE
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
 * @brief In RUN mode, sends the next data line from the file every message_interval seconds.
 *
 * @param[in] arg Unused.
 * @return NULL.
 *
 * Waits on sensor_cond (with a timeout in RUN mode, indefinitely in STOP mode), checks BTD300_is_ready_to_send(), then reads
 * the next line with get_next_line_copy(), parses it and sends it. The serial I/O is done without holding sensor_mutex.
 */
void* sender_thread(void* arg) {
    (void)arg;
    struct timespec ts;
	bool should_send = false;
	int interval = 0;

    while (!atomic_load(&terminate)) {
        pthread_mutex_lock(&sensor_mutex);

        if (atomic_load(&terminate)) { // Re-check under the lock, a wake-up sent before we got here would be lost.
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

		// Determine if we should wait for a specific time or indefinitely
        if (sensor_one != NULL && sensor_one->mode == SMODE_RUN) {
			interval = sensor_one->message_interval; // If we are in polled mode, message_interval is zero.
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
        should_send = (sensor_one != NULL && BTD300_is_ready_to_send(sensor_one));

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
 * @brief Program entry point: opens the serial port and runs the receiver, sender and signal threads.
 *
 * @param[in] argc Argument count.
 * @param[in] argv argv[1] data file path; argv[2] optional serial device (checked with is_valid_tty()); argv[3] optional baud rate;
 * argv[4] optional serial mode (RS485 by default).
 * @return 0 on a clean shutdown, 1 on a start-up failure.
 */
int main(int argc, char *argv[]) {

    if (argc < 2) {
        safe_console_error("Usage: %s <file_path> <serial_device> <baud_rate> <RS422|RS485>\n", argv[0]);
        return 1;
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

	if (init_BTD300_sensor(&sensor_one) != 0) {
        safe_console_error("Failed to initialize sensor_one\n");
	  	cleanup_and_exit(1);
    }
    // block the kill signals here, so the signal thread can capture them and set our atomic_bool 'terminate' to true,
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

	int rc = pthread_create(&sig_thread, NULL, signal_thread, NULL); // pthread_create returns the error code, it does not set errno.
	if (rc != 0) {
		safe_console_error("Failed to create signal thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);
		cleanup_and_exit(1);
	} else sig_thread_created = true;

    rc = pthread_create(&recv_thread, NULL, receiver_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create receiver thread: %s\n", strerror(rc));
        atomic_store(&terminate, true); // needed because sig_thread is running.
		cleanup_and_exit(1);
	} else recv_thread_created = true;

    rc = pthread_create(&send_thread, NULL, sender_thread, NULL);
    if (rc != 0) {
        safe_console_error("Failed to create sender thread: %s\n", strerror(rc));
        atomic_store(&terminate, true); // needed because recv_thread is running
		cleanup_and_exit(1);
	} else send_thread_created = true;

    safe_console_print("Press 'ctrl-c' to quit.\n");

	pthread_join(sig_thread, NULL); // wait until the signal handle thread joins.
	sig_thread_created = false;

    safe_console_print("\rProgram %s terminated.\n", program_name);
	cleanup_and_exit(0);
	return 0; // We won't get here, but it quiets verbose warnings on a no return value.
}
