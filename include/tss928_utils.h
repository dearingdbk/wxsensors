/**
 * @file      tss928_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Structures and prototypes for Vaisala TSS928 emulation.
 */

#ifndef TSS928_UTILS_H
#define TSS928_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#define MAX_FORM_STR 128        ///< Size of a command argument string.
#define MAX_SN_LEN 16           ///< Size of the serial number string.
#define MAX_UNIT_STR 50         ///< Size of the loader, software and copyright strings.
#define DATE_STRING 7           ///< Date string size.
#define TIME_STRING 7           ///< Time string size.
#define MAX_HEADER_STR 7        ///< Data header string size.
#define MAX_SELF_TEST_FLAG 6    ///< Self test flag string size.
#define MAX_FLASHES 4           ///< Flash records kept.
#define MAX_HISTORY_MINS 30     ///< Longest ageing window, in minutes.
#define RANGE_RINGS 2           ///< Range rings: 0 NEAR, 1 DIST.
#define QUADRANTS 8             ///< Quadrants: 0 N, 1 NE, 2 E, 3 SE, 4 S, 5 SW, 6 W, 7 NW.
#define NORTH 0                 ///< Quadrant index.
#define NORTH_EAST 1            ///< Quadrant index.
#define EAST 2                  ///< Quadrant index.
#define SOUTH_EAST 3            ///< Quadrant index.
#define SOUTH 4                 ///< Quadrant index.
#define SOUTH_WEST 5            ///< Quadrant index.
#define WEST 6                  ///< Quadrant index.
#define NORTH_WEST 7            ///< Quadrant index.
#define NEAR 0                  ///< Range ring index, close in.
#define DIST 1                  ///< Range ring index, distant.

#define SECONDS_IN_DAY 86400    ///< Seconds in a day.
#define SECONDS_IN_HOUR 3600    ///< Seconds in an hour.
#define SECONDS_IN_MIN 60       ///< Seconds in a minute.


/// Output mode of the sensor.
typedef enum {
    SMODE_STOP,  ///< No output.
    SMODE_POLL,  ///< Output only on SEND (A command).
    SMODE_RUN,   ///< Periodic output on startup.
    SMODE_FLASH  ///< Output on receipt of a flash.
} TSS928_SMode;

/// Strike counts held per minute in a circular buffer, with running totals over the ageing window.
typedef struct {
	uint32_t ground_history[RANGE_RINGS][QUADRANTS][MAX_HISTORY_MINS]; ///< Ground strikes per ring, quadrant and minute.
	uint32_t ground_totals[RANGE_RINGS][QUADRANTS];                    ///< Ground strikes per ring and quadrant over the window.

	uint32_t overhead_history[MAX_HISTORY_MINS]; ///< Overhead strikes per minute.
	uint32_t overhead_total;                     ///< Overhead strikes over the window.

	uint32_t cloud_history[MAX_HISTORY_MINS];    ///< Cloud flashes per minute.
	uint32_t cloud_total;                        ///< Cloud flashes over the window.

	uint8_t current_minute_index; ///< Slot in the history arrays being filled now.
	uint8_t aging_interval;       ///< Window in minutes: 15, 10, 5 or 30 (J command arguments 1, 2, 3, 4).

	uint32_t total_strikes_since_reset; ///< Every strike added since the last reset or self test.

} StrikeBin;

/// State of the emulated TSS928.
typedef struct {
	uint8_t address;                          ///< Sensor address.
	char serial_number[MAX_SN_LEN];           ///< Serial number.
	char loader_version[MAX_UNIT_STR];        ///< Loader version string (D command).
	char software_version[MAX_UNIT_STR];      ///< Software version string (D and G commands).
	char copyright_information[MAX_UNIT_STR]; ///< Copyright string (D and G commands).
    TSS928_SMode mode;                        ///< Output mode.
    uint16_t message_interval;                ///< Seconds between messages in RUN mode, 0 is polled.
	StrikeBin strikes;                        ///< Strike bins.
	uint16_t overhead;                        ///< Overhead limit, nautical miles.
	uint16_t near;                            ///< Near limit, nautical miles.
    uint16_t distant;                         ///< Distant limit, nautical miles.
	uint16_t rotation_angle;                  ///< Angle of rotation, 0-359 degrees (L command).
    struct timespec last_send_time;           ///< CLOCK_MONOTONIC time of the last periodic message.
    struct timespec sensor_start_time;        ///< CLOCK_MONOTONIC time of start or the last reset (F command).
	struct tm sensor_time;                    ///< Sensor clock (N command), set once and not advanced.
    bool initialized;                         ///< Set once init_TSS928_sensor() has filled the structure.

} TSS928_sensor;

/// Commands the sensor understands.
typedef enum {
    CMD_UNKNOWN,	///< Unrecognized Command
    CMD_SEND, 		///< "A" received from the terminal, send a present weather message.
    CMD_STATUS,  	///< "B" or "*STATUS" received from the terminal, send a status message.
    CMD_SELFTEST,  	///< "C" or "*SELFTEST" recieved from the terminal, send a selftest message.
    CMD_RESET,  	///< "D" or "*RESET" received from the terminal, reset the sensor.
    CMD_TYPETEST, 	///< "E" recieved from the terminal, perform a type test.
    CMD_RUNTIME, 	///< "F" recieved from the terminal, send a system run time message.
    CMD_VERSION, 	///< "G" or "*VERSION" recieved from the terminal, send a version message.
    CMD_FORMAT, 	///< "H" or "*FORMAT" recieved from the terminal, set the data output message. Arguments [0-2] 0 == Poll.
    CMD_DISTANCE, 	///< "I" recieved from the terminal, set the distance unit. Arguments [1-3] 1 == miles.
    CMD_AGING, 		///< "J" recieved from the terminal, set the aging interval. Arguments [1-4] 1 == 15 minutes.
    CMD_DIAGNOSTIC, ///< "K" recieved from the terminal, set diagnostic mode, and run a test. Arguments [1-3].
    CMD_ANGLE, 		///< "L" recieved from the terminal, set the angle of rotation. Arguments [0-359] 0 default.
    CMD_TIME, 		///< "N" or "*TIME" recieved from the terminal, set the current time. Arguments [0-23]:[0-59]:[0-59] 00:00:00 default.
    CMD_NOISE, 		///< "P" or "*NOISE" recieved from the terminal, return the # of optical and enable crossings. Arguments [0] 0 resets the count.
    CMD_EBRATIO,	///< "R" or "*EBRATIO" recieved from the terminal, return the average and standard deviation of the last 20 E/B rations.
    CMD_COMMANDS,	///< "?" or "*?" recieved from the terminal, list available commands.
    CMD_RESTORE 	///< "" or *DEF recieved from the terminal, restore default settings.
} CommandType;

/// One row of cmd_table.
typedef struct {
    const char *name;  ///< Command text, e.g. "A" or "*STATUS".
    CommandType type;  ///< Command it maps to.
	size_t len;        ///< Length of name.
} CommandMap;

/// @cond INTERNAL
#define CMD_ENTRY(str, enum_val) { str, enum_val, sizeof(str) - 1 }
/// @endcond

/// Command names, longest match is handled by parse_command().
static const CommandMap cmd_table[] = {
    CMD_ENTRY("A",			CMD_SEND),
    CMD_ENTRY("B",			CMD_STATUS),
    CMD_ENTRY("*STATUS",	CMD_STATUS),
    CMD_ENTRY("C",			CMD_SELFTEST),
    CMD_ENTRY("*SELFTEST",	CMD_SELFTEST),
    CMD_ENTRY("D",			CMD_RESET),
    CMD_ENTRY("*RESET",		CMD_RESET),
    CMD_ENTRY("E",			CMD_TYPETEST),
    CMD_ENTRY("F",			CMD_RUNTIME),
    CMD_ENTRY("G",			CMD_VERSION),
    CMD_ENTRY("*VERSION",	CMD_VERSION),
    CMD_ENTRY("H",			CMD_FORMAT),
    CMD_ENTRY("*FORMAT",	CMD_FORMAT),
    CMD_ENTRY("I",			CMD_DISTANCE),
    CMD_ENTRY("J",			CMD_AGING),
    CMD_ENTRY("K",			CMD_DIAGNOSTIC),
    CMD_ENTRY("L",			CMD_ANGLE),
    CMD_ENTRY("N",			CMD_TIME),
    CMD_ENTRY("*TIME",		CMD_TIME),
    CMD_ENTRY("P",			CMD_NOISE),
    CMD_ENTRY("*NOISE",		CMD_NOISE),
    CMD_ENTRY("R",			CMD_EBRATIO),
    CMD_ENTRY("*EBRATIO",	CMD_EBRATIO),
    CMD_ENTRY("?",			CMD_COMMANDS),
    CMD_ENTRY("*?",			CMD_COMMANDS),
    CMD_ENTRY("*DEF",		CMD_RESTORE)
};

#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap)) ///< Number of rows in cmd_table.

/// A received command.
typedef struct {
    CommandType type;              ///< The command.
    uint8_t sensor_id;             ///< Target sensor ID (0-9), unused by the TSS928.
    char raw_params[MAX_FORM_STR]; ///< Text after the command, e.g. 2 for J2 or 12:30:00 for N 12:30:00.
} ParsedCommand;

/// Unused, kept for compatibility.
typedef struct {
	char data_header[MAX_HEADER_STR]; ///< Unused.
	uint8_t site_id;                  ///< Unused.
} ParsedMessage;

/** @brief Allocate and default a sensor. */
int init_TSS928_sensor(TSS928_sensor **ptr);
/** @brief True when a periodic message is due. */
bool TSS928_is_ready_to_send(TSS928_sensor *sensor);
/** @brief Clear the strike bins and run time. */
void reset_sensor(TSS928_sensor *sensor);
/** @brief Restore default angle and ageing interval. */
void restore_sensor(TSS928_sensor *sensor);

/** @brief Add ground strikes. */
void record_ground_strike(StrikeBin *bin, uint8_t ring_index, uint8_t quadrant_index, uint16_t strike_count);
/** @brief Add overhead strikes. */
void record_overhead_strike(StrikeBin *bin, uint16_t strike_count);
/** @brief Add cloud flashes. */
void record_cloud_strike(StrikeBin *bin, uint16_t strike_count);
/** @brief Age the bins by one minute. */
void advance_one_minute(StrikeBin *bin);
/** @brief Run the (emulated) self test. */
void conduct_self_test(TSS928_sensor *sensor);
/** @brief Set the sensor clock from hh:mm:ss. */
int update_sensor_time(const char *time_str, struct tm *sensor_time);
/** @brief Change the ageing window. */
void set_aging_interval(StrikeBin *bin, uint8_t new_interval);

#endif
