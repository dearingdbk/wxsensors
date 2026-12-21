/**
 * @file      tss928.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Emulates a Vaisala TSS928 High-Precision Lightning Sensor on a serial port.
 *
 * Four threads run: a receiver (parses and answers commands), a sender (periodic output in RUN mode, which no
 * command currently selects), a data thread (feeds one data file line into the strike bins every 10 s, ages the
 * bins every 60 s and runs the self test every 30 minutes) and a signal thread (orderly shutdown).
 *
 * The data file has 19 comma separated fields per line: 8 NEAR counts (N..NW), 8 DIST counts (N..NW), overhead,
 * cloud and temperature in degrees C. It is read from the start again when it reaches the end.
 *
 * @par Command reference, message formats, sensor notes and modification history
 * @verbatim
 * Purpose:     Emulates a Vaisala TSS928 High-Precision Lightning Sensor.
 * 				This program sets up a serial connection with two threads:
 * 				- Receiver thread: parses and responds to incoming commands
 * 				- Sender thread: periodically transmits data strings in broadcast mode
 *
 * 				Supported commands (per Vaisala TSS928 ASCII protocol):
 * 					A - send a present weather message. (default)
 *					B - send a status message.
 *					C - send a selftest message.
 *					D - reset the sensor.
 *					E - perform a type test.
 *					F - send a system run time message.
 *					G - send a version message.
 *					H - set the data output message. Arguments [0-2] 0 == Poll.
 *					I - set the distance unit. Arguments [1-3] 1 == miles. (NOT IMPLEMENTED, only for the TSS924)
 * 					J - set the aging interval. Arguments [1-4] 1 == 15 minutes.
 *					K - set diagnostic mode, and run a test. Arguments [1-3].
 *					L - set the angle of rotation. Arguments [0-359] 0 default.
 *					N - set the current time. Arguments [0-23]:[0-59]:[0-59] 00:00:00 default.
 *					P - return the # of optical and enable crossings. Arguments [0] 0 resets the count.
 *					R - return the average and standard deviation of the last 20 E/B rations.
 *					? or *? - list available commands.
 *					*DEF - restore default settings.
 *					*STATUS - send a status message.
 *					*SELFTEST - send a selftest message.
 *					*RESET - reset the sensor.
 *					*VERSION - send a version message.
 *					*FORMAT - set the data output message. Arguments [0-2] 0 == Poll.
 *					*TIME - set the current time. Arguments [0-23]:[0-59]:[0-59] 00:00:00 default.
 *					*NOISE - return the # of optical and enable crossings. Arguments [0] 0 resets the count.
 *					*EBRATIO - return the average and standard deviation of the last 20 E/B rations.
 * Output format:	(Standard ASCII Broadcast):
 *					Present Weather Message A\<Enter\>:
 *						NEAR: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						DIST: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						OVHD [0-65535] CLOUD [0-65535] TOTAL [0-65535] [P|F] [00-FF]H [0-99] C [0-65535] [0-65535] [0-65535] [0-65535] [0-65535] [0.000-9.999]\<CR\>\<LF\>
 *
 *					Status Message B\<Enter\>:
 *						FLASHES:\<CR\>\<LF\>
 *						NEAR: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						DIST: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						OVHD [0-65535] CLOUD [0-65535] TOTAL [0-65535]\<CR\>\<LF\>
 *						STROKES:\<CR\>\<LF\>
 *						NEAR: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						DIST: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						OVHD [0-65535] CLOUD [0-65535] TOTAL [0-65535]\<CR\>\<LF\>
 *						PASS [0-65535] FAIL [0-65535] TLOST 0 SLOST 0
 *
 *					Selftest Message C\<Enter\> or every 30 minutes:
 *						[P|F] [00-FF]H [-99-99] C [0-65535] [0-65535] [0-65535] [0-65535] [0-65535] [0.000-9.999]\<CR\>\<LF\>
 *
 *					Reset Message D\<Enter\>:
 *						TSS928 Loader Version 1.5\<CR\>\<LF\>
 *						TSS928 2.0 September 6, 2001
 *						Copyright (c) 2001, Global Atmosperics, Inc.
 *						[P|F] [00-FF]H [-99-99] C [0-65535] [0-65535] [0-65535] [0-65535] [0-65535] [0.000-9.999]\<CR\>\<LF\>
 *
 *					Type test message E\<Enter\>:
 *						ABCDEFGHIJKLMNOPQRSTUVWXYZ 0123456789\<CR\>\<LF\>
 *
 *					System run time message F\<Enter\>:
 *						D [0-65535] H [0-23] M [0-59] S [0-59]\<CR\>\<LF\>
 *
 *					Version Message G\<Enter\>:
 *						TSS928 V2.0 September 6, 2001\<CR\>\<LF\>
 *						Copyright (c) 2001, Global Atmospherics, Inc.\<CR\>\<LF\>
 *
 *					Format Message H\<Enter\>:
 *						Modes: 0\<CR\>\<LF\>
 *					Format Message H 0\<Enter\>:
 *						Modes: 0\<CR\>\<LF\>
 *					Format Message H 1\<Enter\>:
 *						Modes: 1\<CR\>\<LF\>
 *						NEAR: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						DIST: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]\<CR\>\<LF\>
 *						OVHD [0-65535] CLOUD [0-65535] TOTAL [0-65535] [P|F] [00-FF]H [0-99] C [0-65535] [0-65535] [0-65535] [0-65535] [0-65535] [0.000-9.999]\<CR\>\<LF\>
 *					Format Message H 2\<Enter\>:
 *						Modes: 2\<CR\>\<LF\>
 *						[FLASH|CLOUD] [0-4,294,967,294,999] [0-4,294,967,294,999] [0-3] [0-65535] [N|NE|E|SE|S|SW|W|NW|O|C]\<CR\>\<LF\>
 *
 *					Aging Limit Message J[1|2|3|4]\<Enter\>:
 *						A[15|10|5|30]\<CR\>\<LF\>
 *
 *					Angle of Rotation Message L[0-359]\<Enter\>:
 *						R[0-359]\<CR\>\<LF\>
 *
 *					Current Time Message N\<Enter\>:
 *						N [0-23]:[0-59]:[0-59]\<CR\>\<LF\>
 *					Current Time Message N [0-23]:[0-59]:[0-59]\<Enter\>:
 *						N [0-23]:[0-59]:[0-59]\<CR\>\<LF\>
 *
 *					E/B Ration Average and Standard Deviation Message R\<Enter\>:
 *						AVERAGE: [0-9.999] STD: [0-9.999]\<CR\>\<LF\>
 *
 *					List Commands Message ?\<Enter\>:
 *						*DEF\<CR\>\<LF\>
 *						*EBRATIO\<CR\>\<LF\>
 *						*FORMAT\<CR\>\<LF\>
 *						*NOISE\<CR\>\<LF\>
 *						*RESET\<CR\>\<LF\>
 *						*SELFTEST\<CR\>\<LF\>
 *						*STATUS\<CR\>\<LF\>
 *						*TIME\<CR\>\<LF\>
 *						*VERSION\<CR\>\<LF\>
 *						*?\<CR\>\<LF\>
 * 						A\<CR\>\<LF\>
 *						B\<CR\>\<LF\>
 *						C\<CR\>\<LF\>
 *						D\<CR\>\<LF\>
 *						E\<CR\>\<LF\>
 *						F\<CR\>\<LF\>
 *						G\<CR\>\<LF\>
 *						H\<CR\>\<LF\>
 *						I\<CR\>\<LF\>
 * 						J\<CR\>\<LF\>
 *						K\<CR\>\<LF\>
 *						L\<CR\>\<LF\>
 *						N\<CR\>\<LF\>
 *						P\<CR\>\<LF\>
 *						R\<CR\>\<LF\>
 *						?\<CR\>\<LF\>
 *
 * Threat Levels:
 * 				0 - No Activity: No strikes detected within 30 NM
 * 				1 - Distant: Lightning detected between 15-30 NM
 * 				2 - Vicinity: Lightning detected between 5-15 NM
 * 				3 - Overhead: Lightning detected within 0-5 NM
 *
 * Usage:		tss928 \<file_path\> [serial_port_location] [baud_rate] [RS232|RS422|RS485] [any 6th argument]
 *				The serial port must match /dev/tty(S|USB|ACM|V|v|pts/)[0-9]+. Defaults: /dev/ttyUSB0, 9600 baud, RS485.
 *				Any 6th argument makes the status code and reject counters change on each message, to test error output.
 *
 * Example: 	./tss928 data.txt /dev/ttyUSB0 9600 RS232
 *
 * Sensor:      Vaisala TSS928 Lightning Sensor
 * 				- High-precision thunderstorm detection for airport/critical infra
 *				- Technology: Combined patented magnetic direction finding and electric field pulse analysis
 *				- Detection range: 0-30 Nautical Miles (0-56 km)
 *				- Flash types: Detects Cloud-to-Ground (CG) and Intra-Cloud (IC)
 *				- Directional Accuracy: < 2 degrees RMS
 *				- Range Accuracy: Provides distance based on optical/magnetic waveform coincidence
 *				- Sensitivity: High-gain sensors for low-amplitude IC discharge detection
 *				- Operating temperature: -40°C to +55°C
 *				- Output: RS-232, RS-422, or RS-485
 *				- Default baud rate: 9600 (configurable to 19200)
 *
 * Mods:        21/12/2026 - Review fixes: terminate is now an atomic_bool (kill_flag removed, it was never set),
 *                           L angle held in 16 bits (anything above 255 wrapped) and wrapped at 360, J argument parsed
 *                           as an int, commands accept a space before their argument (J 2, N 12:30:00), temperature is
 *                           read under the lock, shutdown wake-ups are sent under their mutexes and the sender re-checks
 *                           terminate under the lock, receiver backs off on a read error, pthread_create() errors are
 *                           reported from its return code, Doxygen comments.
 *
 * @endverbatim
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
#include "tss928_utils.h"

#define SERIAL_PORT "/dev/ttyUSB0"   ///< Default serial port, main() takes an argument to change it.
#define BAUD_RATE   B9600            ///< Default baud rate, main() takes an argument to change it.
#define MAX_LINE_LENGTH 1024         ///< Longest data file line.
#define MAX_CMD_LENGTH 256           ///< Longest command line accepted, in characters.
#define MAX_MSG_LENGTH 512           ///< Size of the message build buffer.
#define CPU_WAIT_USEC 10000          ///< Receiver sleep when the port has no data, in microseconds.
#define MINUTE_INTERVAL 60           ///< Seconds between ageing the strike bins.
#define THIRTY_MIN_INTERVAL 1800     ///< Seconds between self tests.

#define DEBUG_MODE ///< Comment this line out to disable all debug prints.

/// @cond INTERNAL
#ifdef DEBUG_MODE
    #define DEBUG_PRINT(fmt, ...) printf("DEBUG: " fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(fmt, ...) // Becomes empty space during compilation
#endif
/// @endcond


FILE *file_ptr = NULL;  ///< Data file, one line per 10 s. Access is guarded by file_mutex.
char *file_path = NULL; ///< Path to the data file (points into argv).

/// Set to true to ask every thread to finish. Written by the signal thread and cleanup_and_exit().
atomic_bool terminate = false;

int serial_fd = -1;                    ///< Open serial port, -1 when closed.
const char *program_name = "unknown";  ///< argv[0], used in console messages.

/// The emulated sensor. Allocated in main(), freed in cleanup_and_exit(). Guarded by sensor_mutex.
TSS928_sensor *sensor_one = NULL;

// Synchronization primitives
/*	MUTEX		|	OWNS
	send_mutex	|	sensor_one->mode, sensor_one->message_interval, sensor_one->last_send_time, sensor_cond
	data_mutex	|	sensor_one->StrikeBin, advance_one_minute()
	file_mutex	|	file_ptr
*/
static pthread_mutex_t file_mutex = PTHREAD_MUTEX_INITIALIZER;       ///< Protects file_ptr / file access.
static pthread_mutex_t sensor_mutex = PTHREAD_MUTEX_INITIALIZER;     ///< Protects sensor_one, temperature and the strike bins.
static pthread_mutex_t data_sleep_mutex = PTHREAD_MUTEX_INITIALIZER; ///< Pairs with data_sleep_cond for the data thread sleep.
static pthread_cond_t  sensor_cond;     ///< Wakes the sender thread. Initialised in main() to allow CLOCK_MONOTONIC.
static pthread_cond_t  data_sleep_cond; ///< Wakes the data thread early on shutdown. Initialised in main() to allow CLOCK_MONOTONIC.

// Global pointers to receiver and sender threads.
pthread_t recv_thread; ///< Receiver thread.
pthread_t send_thread; ///< Sender thread.
pthread_t data_thread; ///< Data collection thread.
pthread_t sig_thread;  ///< Signal thread.

bool recv_thread_created = false; ///< recv_thread needs joining.
bool send_thread_created = false; ///< send_thread needs joining.
bool data_thread_created = false; ///< data_thread needs joining.
bool sig_thread_created = false;  ///< sig_thread needs joining.

bool sensor_cond_init = false;      ///< sensor_cond has been initialised.
bool data_sleep_cond_init = false;  ///< data_sleep_cond has been initialised.

bool throw_errors = false;  ///< Set by any 6th command line argument, makes the status code and reject counts change on each message.
int8_t temperature = 0;     ///< Last temperature (degrees C) read from the data file. Guarded by sensor_mutex.

static uint8_t total_rej = 0; ///< Rejected stroke count shown in the message, only changes when throw_errors is set.
static uint8_t min_e_b = 0;   ///< Minimum E/B ratio count shown in the message, only changes when throw_errors is set.
static uint8_t max_e_b = 0;   ///< Maximum E/B ratio count shown in the message, only changes when throw_errors is set.
static uint8_t max_b = 0;     ///< Maximum B count shown in the message, only changes when throw_errors is set.

/**
 * @brief Stops the threads, releases every resource and exits the program.
 *
 * Sets @ref terminate, wakes the sender and data threads (each under its own mutex so the wake-up cannot be
 * missed), joins the threads that were created, frees the sensor, closes the serial port and data file, and calls exit().
 *
 * @param[in] exit_code Exit status passed to exit().
 *
 * @note Safe to call from main() at any point during start-up; only the resources already created are released.
 */
void cleanup_and_exit(int exit_code) {
	pthread_mutex_lock(&sensor_mutex); // Lock before changing terminate to true.
    atomic_store(&terminate, true);
    if (sensor_cond_init) pthread_cond_broadcast(&sensor_cond);
    pthread_mutex_unlock(&sensor_mutex);
	pthread_mutex_lock(&data_sleep_mutex); // Broadcast under the lock, or the data thread can miss it and sleep out its 10 s.
	if (data_sleep_cond_init) pthread_cond_broadcast(&data_sleep_cond);
	pthread_mutex_unlock(&data_sleep_mutex);

	if (recv_thread_created) {
        pthread_join(recv_thread, NULL);
        recv_thread_created = false;
    }
    if (send_thread_created) {
        pthread_join(send_thread, NULL);
        send_thread_created = false;
    }
	if (data_thread_created) {
		pthread_join(data_thread, NULL);
		data_thread_created = false;
	}
	if (sig_thread_created) {
		pthread_cancel(sig_thread);
		pthread_join(sig_thread, NULL);
		sig_thread_created = false;
	}

    pthread_mutex_destroy(&file_mutex);
	pthread_mutex_destroy(&sensor_mutex);
	pthread_mutex_destroy(&data_sleep_mutex);
	if (sensor_cond_init) pthread_cond_destroy(&sensor_cond);
	if (data_sleep_cond_init) pthread_cond_destroy(&data_sleep_cond);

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

// ---------------- Custom functions ----------------
/**
 * @brief Returns the next single-bit mask in the sequence 0x01, 0x02, 0x04 ... 0x80, 0x00, 0x01 ...
 *
 * Used with @ref throw_errors to walk a single set bit through the status code, so each message shows a different error flag.
 *
 * @return The next mask. Keeps its state between calls (not thread safe).
 */
uint8_t next_bit_mask(void) {
    static uint8_t mask = 0x00u;

    if (mask == 0x00u) {
        mask = 0x01u;
    } else {
        mask = (uint8_t)(mask << 1);
    }
    return mask;
}


// ---------------- Command handling ----------------


/**
 * @brief Loads one data file line into the strike bins and the temperature.
 *
 * The line is comma separated: 8 NEAR counts (N, NE, E, SE, S, SW, W, NW), 8 DIST counts in the same order,
 * then overhead, cloud and temperature (degrees C), e.g. 0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,20. The counts are
 * added to the current minute of the bins. Missing trailing fields are left alone.
 *
 * @param[in,out] msg The line to parse. strtok_r() writes NULs into it.
 *
 * @note Runs under sensor_mutex. Empty fields are skipped by strtok_r(), so a double comma shifts every later field.
 */
void parse_message(char *msg) {
	// RANGE_RINGS 2 // 0:NEAR, 1:DIST
	// QUADRANTS 8 //0:N, 1:NE, 2:E, 3:SE, 4:S, 5:SW, 6:W, 7:NW
	char *saveptr; // Our place keeper in the msg string.
	char *token; // Where we temporarily store each token.
    pthread_mutex_lock(&sensor_mutex); // Lock before IO on sensor_one.
	// These are pulled from a text file in this format:
	//	NEAR N,NEAR NE, NEAR E,NEAR SE,NEAR S,NEAR SW,NEAR W,NEAR NW,DIST N,DIST NE,DIST E,DIST SE,DIST S,DIST SW,DIST W,DIST NW, OVHD, CLOUD TEMP
	//	  0		 0		  0		 0		 0		0		0		0	   0	  0		  0		 0		 0		0		0	   0		0	   0   27
	if ((token = strtok_r(msg, ",", &saveptr))) record_ground_strike(&sensor_one->strikes, NEAR, NORTH, (uint16_t)atoi(token)); // Range Ring 0 (NEAR), Quadrant 0 (N)
	/// @cond INTERNAL
   	#define NEXT_T strtok_r(NULL, ",", &saveptr) // Small macro to keep the code below cleaner.
	/// @endcond
   	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, NEAR, NORTH_EAST, (uint16_t)atoi(token)); 	// Range Ring 0 (NEAR), Quadrant 1 (NE)
   	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, NEAR, EAST, (uint16_t)atoi(token)); 		// Range Ring 0 (NEAR), Quadrant 2 (E)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, NEAR, SOUTH_EAST, (uint16_t)atoi(token)); 	// Range Ring 0 (NEAR), Quadrant 3 (SE)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, NEAR, SOUTH, (uint16_t)atoi(token)); 		// Range Ring 0 (NEAR), Quadrant 4 (S)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, NEAR, SOUTH_WEST, (uint16_t)atoi(token)); 	// Range Ring 0 (NEAR), Quadrant 5 (SW)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, NEAR, WEST, (uint16_t)atoi(token)); 		// Range Ring 0 (NEAR), Quadrant 6 (W)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, NEAR, NORTH_WEST, (uint16_t)atoi(token)); 	// Range Ring 0 (NEAR), Quadrant 7 (NW)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, NORTH, (uint16_t)atoi(token)); 		// Range Ring 1 (DIST), Quadrant 0 (N)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, NORTH_EAST, (uint16_t)atoi(token));	// Range Ring 1 (DIST), Quadrant 1 (NE)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, EAST, (uint16_t)atoi(token));		// Range Ring 1 (DIST), Quadrant 2 (E)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, SOUTH_EAST, (uint16_t)atoi(token));	// Range Ring 1 (DIST), Quadrant 3 (SE)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, SOUTH, (uint16_t)atoi(token));		// Range Ring 1 (DIST), Quadrant 4 (S)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, SOUTH_WEST, (uint16_t)atoi(token));	// Range Ring 1 (DIST), Quadrant 5 (SW)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, WEST, (uint16_t)atoi(token));		// Range Ring 1 (DIST), Quadrant 6 (W)
	if ((token = NEXT_T)) record_ground_strike(&sensor_one->strikes, DIST, NORTH_WEST, (uint16_t)atoi(token));	// Range Ring 1 (DIST), Quadrant 7 (NW)
	if ((token = NEXT_T)) record_overhead_strike(&sensor_one->strikes, (uint16_t)atoi(token));					// Overhead Strikes
	if ((token = NEXT_T)) record_cloud_strike(&sensor_one->strikes, (uint16_t)atoi(token));						// Cloud Lightning
	if ((token = NEXT_T)) temperature =  (int8_t)atoi(token);						                            // Temperature
	#undef NEXT_T
    pthread_mutex_unlock(&sensor_mutex); // Unlock after IO on sensor_one.
}

/**
 * @brief Sends the three line present weather message (command A) on the serial port.
 *
 * Takes a copy of the sensor and the temperature under sensor_mutex, then writes NEAR, DIST and the OVHD / CLOUD /
 * TOTAL / status line outside the lock. The ground counts are summed over the ageing window.
 *
 * @note When @ref throw_errors is set the status code and counters change on every call.
 */
void process_and_send(void) {
	//	NEAR: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]<CR><LF>
 	//	DIST: N [0-65535] NE [0-65535] E [0-65535] SE [0-65535] S [0-65535] SW [0-65535] W [0-65535] NW [0-65535]<CR><LF>
 	//	OVHD [0-65535] CLOUD [0-65535] TOTAL [0-65535] [P|F] [00-FF]H [0-99] C [0-65535] [0-65535] [0-65535] [0-65535] [0-65535] [0.000-9.999]<CR><LF>

	int temp_total = 0;

    pthread_mutex_lock(&sensor_mutex); // Lock before IO on sensor_one.
	for (int i = 0; i < RANGE_RINGS; i++) {
		for (int j = 0; j < QUADRANTS; j++) {
			temp_total += sensor_one->strikes.ground_totals[i][j];
		}
	}
    TSS928_sensor local_sensor = *sensor_one;
	int8_t local_temperature = temperature; // Read under the lock, parse_message() writes it under the lock.
    pthread_mutex_unlock(&sensor_mutex); // Unlock after IO on sensor_one.
	safe_serial_write(serial_fd, "NEAR: N %u NE %u E %u SE %u S %u SW %u W %u NW %u\r\n"
								 "DIST: N %u NE %u E %u SE %u S %u SW %u W %u NW %u\r\n"
								 "OVHD %u CLOUD %u TOTAL %u %c %02xH %d C %u %u %u %u %u %.3f\r\n",
									local_sensor.strikes.ground_totals[NEAR][NORTH], 		// NEAR N
									local_sensor.strikes.ground_totals[NEAR][NORTH_EAST],	// NEAR NE
									local_sensor.strikes.ground_totals[NEAR][EAST],			// NEAR E
									local_sensor.strikes.ground_totals[NEAR][SOUTH_EAST],	// NEAR SE
									local_sensor.strikes.ground_totals[NEAR][SOUTH],			// NEAR S
									local_sensor.strikes.ground_totals[NEAR][SOUTH_WEST],	// NEAR SW
									local_sensor.strikes.ground_totals[NEAR][WEST],			// NEAR W
									local_sensor.strikes.ground_totals[NEAR][NORTH_WEST],	// NEAR NW
									local_sensor.strikes.ground_totals[DIST][NORTH],			// DIST N
									local_sensor.strikes.ground_totals[DIST][NORTH_EAST],	// DIST NE
									local_sensor.strikes.ground_totals[DIST][EAST],			// DIST E
									local_sensor.strikes.ground_totals[DIST][SOUTH_EAST],	// DIST SE
									local_sensor.strikes.ground_totals[DIST][SOUTH],			// DIST S
									local_sensor.strikes.ground_totals[DIST][SOUTH_WEST],	// DIST SW
									local_sensor.strikes.ground_totals[DIST][WEST],			// DIST W
									local_sensor.strikes.ground_totals[DIST][NORTH_WEST],	// DIST NW
									local_sensor.strikes.overhead_total,						// OVHD
									local_sensor.strikes.cloud_total,						// CLOUD
									temp_total,												// TOTALS
									(throw_errors) ? 'F' : 'P',													// char P | F Pass or Fail
									(throw_errors) ? next_bit_mask() : 0,					// Status Code 00-FF Put a 0 back in here when done testing.
									local_temperature,									// Temperature.
									local_sensor.strikes.total_strikes_since_reset,			// Total Strikes since Self Test
									(throw_errors) ? total_rej++ : 0,					 	// Total rejected strokes
									(throw_errors) ? min_e_b++ : 0,							// Total rejected by minimum EB ratio since last selftest
									(throw_errors) ? max_e_b++ : 0,							// Total rejected by maximum EB ratio since last selftest
									(throw_errors) ? max_b++ : 0,							// Total rejected by minimum B amplitude since last selftest
									0.0);													// Average E/B Ration since last selftest

    // pthread_mutex_unlock(&sensor_mutex); // Unlock after IO on sensor_one.
}

/**
 * @brief Translates a received line into a command type.
 *
 * Leading control characters and spaces are skipped. Matching is case insensitive. A command letter may be
 * followed directly by its argument (J2), by a space (J 2) or by the end of the line. Anything after it, up to
 * CR/LF, is copied to p_cmd->raw_params for the handler.
 *
 * @param[in]  buf The received line, NUL terminated.
 * @param[out] cmd Cleared, then filled with the command type and raw parameters.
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
            if (next == '\0' || isalnum((unsigned char)next) || isspace((unsigned char)next)) { // If the command is terminated, or has additional text i.e. J2, J 2, N 12:30:00.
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
 * @brief Acts on a parsed command and sends the response on the serial port.
 *
 * Sensor state is only touched under sensor_mutex, and the serial write is made by safe_serial_write().
 *
 * @param[in]     cmd   The command type returned by parse_command().
 * @param[in,out] p_cmd The parsed command. raw_params holds the argument text (J, L and N).
 *
 * @note A resets the strike bins after each poll (the CS AeroX workaround, marked TODO in the code).
 * @note H, I, K, P and R are accepted but not answered yet.
 */
void handle_command(CommandType cmd, ParsedCommand *p_cmd) {
	switch (cmd) {
		case CMD_SEND:
			process_and_send();
            fflush(NULL);  // Flush all output streams
			// TODO: Remove this, once CS fixes bug.
            pthread_mutex_lock(&sensor_mutex);
			reset_sensor(sensor_one); // Wipes the strike bins after a poll. Kludge fix due to a bug in CS AeroX. 
			pthread_mutex_unlock(&sensor_mutex);
            // TODO: Remove up to here.
			break;
		case CMD_STATUS:
			// TODO: NOT Implemented fully, STATUS message sends flashes and strokes.
			process_and_send();	
            fflush(NULL);  // Flush all output streams
            break;
		case CMD_RESET:
			pthread_mutex_lock(&sensor_mutex);
			reset_sensor(sensor_one);
			safe_serial_write(serial_fd, "%s\n%s\n%s\n%c %02xH %d C %u %u %u %u %u %f\r\n",
							   sensor_one->loader_version,
							   sensor_one->software_version,
							   sensor_one->copyright_information,
							   'P', 0, temperature, sensor_one->strikes.total_strikes_since_reset, 0, 0, 0, 0, 0.000);
			pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_SELFTEST:
			pthread_mutex_lock(&sensor_mutex);
			conduct_self_test(sensor_one);
			safe_serial_write(serial_fd, "%c %02xH %d C %u %u %u %u %u %f\r\n",'P', 0, temperature, sensor_one->strikes.total_strikes_since_reset, 0, 0, 0, 0, 0.000);
			pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_TYPETEST:
			safe_serial_write(serial_fd, "ABCDEFGHIJKLMNOPQRSTUVWXYZ 0123456789\r\n");
			break;
		case CMD_RUNTIME: {
			struct timespec current_time;
			clock_gettime(CLOCK_MONOTONIC, &current_time);
			pthread_mutex_lock(&sensor_mutex);
			long total_seconds = current_time.tv_sec - sensor_one->sensor_start_time.tv_sec;
			safe_serial_write(serial_fd, "D %ld H %ld M %ld S %ld\r\n",
												(total_seconds / SECONDS_IN_DAY),
												((total_seconds % SECONDS_IN_DAY) / SECONDS_IN_HOUR),
												((total_seconds % SECONDS_IN_HOUR) / SECONDS_IN_MIN),
												(total_seconds % 60));
			pthread_mutex_unlock(&sensor_mutex);
			break;
		}
		case CMD_VERSION:
			pthread_mutex_lock(&sensor_mutex);
			safe_serial_write(serial_fd,"%s\n%s\r\n", sensor_one->software_version, sensor_one->copyright_information);
			pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_FORMAT:
			//TODO: Implement a handler for changing the format, currently Aero software only handles polled.
			break;
		case CMD_DIAGNOSTIC:
			//TODO: Implement a handler for handling diagnostics.
			break;
		case CMD_AGING:{
			int arg = atoi(p_cmd->raw_params); // An int, a uint8_t would wrap i.e. 257 would become 1.
            uint8_t new_interval = 0;
			switch (arg) {
				case 1:
					new_interval = 15;
					break;
				case 2:
					new_interval = 10;
					break;
				case 3:
					new_interval = 5;
					break;
				case 4:
					new_interval = 30;
					break;
				default:
					break;
			}

			pthread_mutex_lock(&sensor_mutex);
			if (new_interval > 0) {
                set_aging_interval(&sensor_one->strikes, new_interval);
            }
            safe_serial_write(serial_fd,"A%u\r\n", sensor_one->strikes.aging_interval);
			pthread_mutex_unlock(&sensor_mutex);
			break;
		}
		case CMD_ANGLE:{
			int new_rotation_angle = atoi(p_cmd->raw_params); // An int, the angle goes up to 359 which does not fit in a uint8_t.
				if (new_rotation_angle < 0) new_rotation_angle = 0;
				pthread_mutex_lock(&sensor_mutex);
				sensor_one->rotation_angle = (uint16_t)(new_rotation_angle % 360); // modulus by 360 to ensure the new angle is within 0-359.
			safe_serial_write(serial_fd,"A%u\r\n", sensor_one->rotation_angle);
			pthread_mutex_unlock(&sensor_mutex);
			break;
		}
		case CMD_TIME:
			pthread_mutex_lock(&sensor_mutex);
			if (p_cmd->raw_params[0] == '\0') {
				safe_serial_write(serial_fd, "N %02d:%02d:%02d\r\n", sensor_one->sensor_time.tm_hour, sensor_one->sensor_time.tm_min, sensor_one->sensor_time.tm_sec);
			} else {
				update_sensor_time(p_cmd->raw_params, &sensor_one->sensor_time);
				safe_serial_write(serial_fd, "N %02d:%02d:%02d\r\n", sensor_one->sensor_time.tm_hour, sensor_one->sensor_time.tm_min, sensor_one->sensor_time.tm_sec);
			}
			pthread_mutex_unlock(&sensor_mutex);
			break;
		case CMD_NOISE:
			// TODO: Likely not required.
			break;
		case CMD_EBRATIO:
			// TODO: Likely not required.
			break;
		case CMD_COMMANDS:
			safe_serial_write(serial_fd,"*DEF\n"
										"*EBRATIO\n"
										"*FORMAT\n"
										"*NOISE\n"
										"*RESET\n"
										"*SELFTEST\n"
										"*STATUS\n"
										"*TIME\n"
										"*VERSION\n"
										"*?\n"
										"A\n"
										"B\n"
										"C\n"
										"D\n"
										"E\n"
										"F\n"
										"G\n"
										"H\n"
										"I\n"
										"J\n"
										"K\n"
										"L\n"
										"N\n"
										"P\n"
										"R\n"
										"?\n");
			break;
		case CMD_RESTORE:
			pthread_mutex_lock(&sensor_mutex);
			restore_sensor(sensor_one); // Resets the sensor to default settings.
			pthread_mutex_unlock(&sensor_mutex);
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
 * Sets @ref terminate and wakes the sender and data threads so every thread can leave its loop and be joined.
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

    pthread_mutex_lock(&data_sleep_mutex);
    pthread_cond_broadcast(&data_sleep_cond);
    pthread_mutex_unlock(&data_sleep_mutex);


    return NULL;
}



/**
 * @brief Reads the serial port, assembles lines and runs each as a command.
 *
 * Each CR or LF terminated line is passed to parse_command() and then handle_command(). Backs off briefly when
 * the port has no data or reports a read error.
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
 * @brief Sends a message every message_interval seconds while the sensor is in RUN mode.
 *
 * In any other mode the thread sleeps until signalled. It re-checks @ref terminate under sensor_mutex before
 * each wait so a shutdown wake-up cannot be lost.
 *
 * @param[in] arg Unused.
 * @return NULL when @ref terminate is set.
 * @note No command sets RUN mode yet (the mode starts as SMODE_POLL), so this thread is idle.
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
            pthread_cond_wait(&sensor_cond, &sensor_mutex); // pthread_cond_wait atomically releases the mutex while it sleeps, so receiver_thread can actually acquire sensor_mutex.
        }

        if (atomic_load(&terminate)) {
            pthread_mutex_unlock(&sensor_mutex);
            break;
        }

        // is_ready_to_send() handles the interval and timing logic internally, and checks if the sensor is Polling or Continuous.
        should_send = (sensor_one != NULL && TSS928_is_ready_to_send(sensor_one));

		pthread_mutex_unlock(&sensor_mutex);  // <-- UNLOCK BEFORE I/O

        // Do I/O operations WITHOUT holding the mutex
        if (should_send) {
                process_and_send();
                fflush(NULL);  // Flush all output streams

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
 * @brief Feeds the strike bins from the data file.
 *
 * Every 10 s reads one line from the data file and passes it to parse_message(). Every 60 s ages the bins with
 * advance_one_minute(), and every 30 minutes runs conduct_self_test(). Never sends data, that is the sender
 * thread's job. The 10 s sleep ends early on shutdown.
 *
 * @param[in] arg Unused.
 * @return NULL when @ref terminate is set.
 */
void* data_collection_thread(void* arg) {
    (void)arg;
    struct timespec ts;
    time_t last_buffer_update;
	time_t last_thirty_minute_update;

    // Snapshot the start time so the 60s window begins from thread start
    clock_gettime(CLOCK_MONOTONIC, &ts);
    last_buffer_update = ts.tv_sec;
	last_thirty_minute_update = ts.tv_sec;

    while (!atomic_load(&terminate)) {
		// 10s sleep — only woken early by terminate
        clock_gettime(CLOCK_MONOTONIC, &ts);
        ts.tv_sec += 10;

        pthread_mutex_lock(&data_sleep_mutex);
        while (!atomic_load(&terminate)) {
            int rc = pthread_cond_timedwait(&data_sleep_cond, &data_sleep_mutex, &ts);
            if (rc == ETIMEDOUT) break;
        }
        pthread_mutex_unlock(&data_sleep_mutex);

        if (atomic_load(&terminate)) break;

        // --- Read one line and parse into shared_msg ---
        char *line = get_next_line_copy(file_ptr, &file_mutex);
        if (line) {
            parse_message(line);
            free(line);
            line = NULL;
        }

        // Every 60s: update circular buffer
        clock_gettime(CLOCK_MONOTONIC, &ts);
        if ((ts.tv_sec - last_buffer_update) >= MINUTE_INTERVAL) {
            pthread_mutex_lock(&sensor_mutex);
            advance_one_minute(&sensor_one->strikes); // Advance the circular buffer
            pthread_mutex_unlock(&sensor_mutex);
            last_buffer_update = ts.tv_sec;
        }

        // Every 30 minutes: update the self-test values.
		if ((ts.tv_sec - last_thirty_minute_update) >= THIRTY_MIN_INTERVAL) {
    		pthread_mutex_lock(&sensor_mutex);
			conduct_self_test(sensor_one);  // Conducts the resets of the sensor every 30 minutes.
		    pthread_mutex_unlock(&sensor_mutex);
   			last_thirty_minute_update = ts.tv_sec;
		}
    }
    return NULL;
}


/**
 * @brief Opens the data file and serial port, starts the threads and waits for a signal.
 *
 * Usage: tss928 \\<file_path\\> [serial_device] [baud_rate] [RS232|RS422|RS485] [test_errors]
 * To change an argument, supply every argument before it too.
 *
 * @param[in] argc Argument count.
 * @param[in] argv Arguments: @n
 *   file_path - data file, one line per 10 s. @n
 *   serial_device - must match ^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$ (see is_valid_tty()), default /dev/ttyUSB0. @n
 *   baud_rate - passed to get_baud_rate(), default 9600. @n
 *   mode - RS232, RS422 or RS485 (default). @n
 *   test_errors - any text, sets @ref throw_errors.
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

    // Specifically to test error output, add any 6th flag.
    throw_errors = (argc >=6) ? true : false;
   
    serial_fd = open_serial_port(device, baud, mode);

    if (serial_fd < 0) {
        cleanup_and_exit(1);
    }

	if (init_TSS928_sensor(&sensor_one) != 0) {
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
    pthread_cond_init(&data_sleep_cond, &attr); // Initialize the global variable here
	data_sleep_cond_init = true;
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

	rc = pthread_create(&data_thread, NULL, data_collection_thread, NULL);
	if (rc != 0) {
        safe_console_error("Failed to create data collection thread: %s\n", strerror(rc));
        atomic_store(&terminate, true);
        cleanup_and_exit(1);
    } else data_thread_created = true;

    safe_console_print("Press 'ctrl-c' to quit.\n");
	pthread_join(sig_thread, NULL);
	sig_thread_created = false;
    safe_console_print("\rProgram %s terminated.\n", program_name);
	cleanup_and_exit(0);
	return 0; // We won't get here, but it quiets verbose warnings on a no return value.
}

