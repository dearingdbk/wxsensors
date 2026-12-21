/**
 * @file      windobserver75_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Structures and prototypes for Gill Wind Observer 75 emulation.
 */

#ifndef WO75_UTILS_H
#define WO75_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#define MAX_FORM_STR 128          ///< Size of a command argument string.
#define MAX_SN_LEN 16             ///< Serial number string size (unused).
#define MAX_UNIT_STR 50           ///< Unit string size (unused).
#define DATE_STRING 7             ///< Date string size (unused).
#define TIME_STRING 7             ///< Time string size (unused).
#define MAX_HEADER_STR 7          ///< Header string size (unused).
#define MAX_SELF_TEST_FLAG 6      ///< Self test flag string size (unused).
#define NS_PER_SEC 1000000000LL   ///< Nanoseconds in a second.

/// Output period in nanoseconds for each output rate in Hz. Index 0 means no continuous sending.
static const long HZ_TO_NANOSECONDS[] = {
	0,                 // 0 Hz (Polled/Stop)
    1000000000L,       // 1 Hz
    500000000L,        // 2 Hz
    333333333L,        // 3 Hz
	250000000L,        // 4 Hz (Default)
	200000000L,        // 5 Hz
	166666666L,        // 6 Hz
	142857142L,        // 7 Hz
	125000000L,        // 8 Hz
	111111111L,        // 9 Hz
	100000000L         // 10 Hz
};

/// Units letter for each unit number: U1 m/s, U2 knots, U3 mph, U4 km/h, U5 feet per minute.
static const char NUM_TO_UNITS[] = {
	'X',	// 0 = NIL
	'M',	// U1 - Metres per second (m/s)
	'N',	// U2 - Knots (knots)
	'P',	// U3 - Miles per hour (MPH)
	'K',	// U4 - Kilometres per hour (kph)
	'F'		// U5 - feet per minute (fpm)
};

/// Output mode of the sensor.
typedef enum {
    SMODE_M1,  ///< ASCII UV continuous.
    SMODE_M2,  ///< ASCII POLAR continuous.
    SMODE_M3,  ///< ASCII UV polled.
    SMODE_M4,  ///< ASCII POLAR polled.
    SMODE_M5,  ///< NMEA continuous.
    SMODE_M14, ///< ASCII POLAR polled averaged.
    SMODE_M15  ///< ASCII POLAR continuous averaged.
} WO75_SMode;

/// State of the emulated Wind Observer 75.
typedef struct {
	char address; ///< Sensor address, A-Z.
	char units;	  ///< Units letter: M, N, P, K or F (U1 to U5). Default M, metres per second.
    WO75_SMode mode;   ///< Output mode.
    long output_rate;  ///< Output period in nanoseconds, from 1 to 10 Hz. Default 4 Hz (0.25 s).
    struct timespec last_send_time;     ///< CLOCK_MONOTONIC time of the last continuous message.
    struct timespec sensor_start_time;  ///< CLOCK_MONOTONIC time of start.
	struct tm sensor_time;              ///< Sensor clock.
    bool initialized;  ///< Set once init_WO75_sensor() has filled the structure.
} WO75_sensor;

/// Commands the sensor understands.
typedef enum {
    CMD_UNKNOWN,	///< Unrecognized command.
    CMD_ENABLE, 	///< "?" received from the terminal, switches a polled mode to continuous.
    CMD_POLL,  		///< "A" to "Z" received from the terminal, send output generated.
    CMD_DISABLE,  	///< "!" received from the terminal, switches a continuous mode to polled.
    CMD_UNIT_ID,  	///< "&" received from the terminal, send unit ID.
    CMD_CONFIG	 	///< "*" received from the terminal, enter configuration mode (not implemented).
} CommandType;

/// One row of cmd_table.
typedef struct {
    const char *name;  ///< Command text.
    CommandType type;  ///< Command it maps to.
	size_t len;        ///< Length of name.
} CommandMap;

/// @cond INTERNAL
#define CMD_ENTRY(str, enum_val) { str, enum_val, sizeof(str) - 1 }
/// @endcond

/// Command characters, A to Z all map to the poll command.
static const CommandMap cmd_table[] = {
    CMD_ENTRY("?",			CMD_ENABLE),
    CMD_ENTRY("A",			CMD_POLL),
    CMD_ENTRY("B",			CMD_POLL),
    CMD_ENTRY("C",			CMD_POLL),
    CMD_ENTRY("D",			CMD_POLL),
    CMD_ENTRY("E",			CMD_POLL),
    CMD_ENTRY("F",			CMD_POLL),
    CMD_ENTRY("G",			CMD_POLL),
    CMD_ENTRY("H",			CMD_POLL),
    CMD_ENTRY("I",			CMD_POLL),
    CMD_ENTRY("J",			CMD_POLL),
    CMD_ENTRY("K",			CMD_POLL),
    CMD_ENTRY("L",			CMD_POLL),
    CMD_ENTRY("M",			CMD_POLL),
    CMD_ENTRY("N",			CMD_POLL),
    CMD_ENTRY("O",			CMD_POLL),
    CMD_ENTRY("P",			CMD_POLL),
    CMD_ENTRY("Q",			CMD_POLL),
    CMD_ENTRY("R",			CMD_POLL),
    CMD_ENTRY("S",			CMD_POLL),
    CMD_ENTRY("T",			CMD_POLL),
    CMD_ENTRY("U",			CMD_POLL),
    CMD_ENTRY("V",			CMD_POLL),
    CMD_ENTRY("W",			CMD_POLL),
    CMD_ENTRY("X",			CMD_POLL),
    CMD_ENTRY("Y",			CMD_POLL),
    CMD_ENTRY("Z",			CMD_POLL),
    CMD_ENTRY("!",			CMD_DISABLE),
    CMD_ENTRY("&",			CMD_UNIT_ID),
    CMD_ENTRY("*",			CMD_CONFIG)
};

#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap)) ///< Number of rows in cmd_table.

/// A received command.
typedef struct {
    CommandType type;               ///< The command.
    char sensor_id;                 ///< Target sensor ID, A-Z (set for single letter commands).
    char raw_params[MAX_FORM_STR];  ///< Text after the command.
} ParsedCommand;

/// One wind reading from the data file.
typedef struct {
	char msg_address;         ///< Address from the data file.
	uint16_t wind_direction;  ///< Direction, degrees.
	float wind_speed;         ///< Speed in the sensor units.
	char msg_units;           ///< Units letter, copied from the sensor.
	uint8_t msg_status;       ///< Status code, 0 if missing from the line.
} ParsedMessage;

/** @brief Allocate and default a sensor. */
int init_WO75_sensor(WO75_sensor **ptr);
/** @brief True when the sensor is in a continuous mode. */
bool WO75_is_ready_to_send(WO75_sensor *sensor);

#endif
