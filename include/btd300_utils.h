/**
 * @file     btd300_utils.h
 * @author   Bruce Dearing
 * @date     21/12/2026
 * @version  1.1
 * @brief    Structures and prototypes for the Biral BTD-300 thunderstorm detector emulation.
 */

#ifndef BTD300_UTILS_H
#define BTD300_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#define MAX_FORM_STR 128 ///< Maximum length of the raw command parameters.
#define MAX_SN_LEN 16 ///< Maximum length of the serial number string, including the NUL.
#define MAX_UNIT_STR 32 ///< Maximum length of a unit string.
#define DATE_STRING 7 ///< Size of a DDMMYY string including the NUL.
#define TIME_STRING 7 ///< Size of a HHMMSS string including the NUL.
#define MAX_HEADER_STR 7 ///< Size of the data header string ("DATA:") including the NUL.
#define MAX_SELF_TEST_FLAG 6 ///< Size of the self test flag string (5 characters) including the NUL.
#define MAX_FLASHES 4 ///< Maximum number of flashes in one message.

/** @brief Operating mode of the sensor. */
typedef enum {
    SMODE_STOP,  ///< No output.
    SMODE_POLL,  ///< Output only on SEND.
    SMODE_RUN,   ///< Continuous output on startup.
    SMODE_SEND   ///< Output once on startup, then STOP.
} BTD300_SMode;


/** @brief State of the emulated BTD-300 sensor. */
typedef struct {
    // Identity
	uint8_t address;                  ///< Site (sensor) address.
	char serial_number[MAX_SN_LEN];   ///< Serial number string.

    // Configuration
    BTD300_SMode mode;                ///< Current operating mode.
    uint16_t message_interval;        ///< 0, or 2-600 seconds - 0 is polled.
	uint16_t overhead;                ///< Overhead flash limit, decametres.
	uint16_t vicinity;                ///< Vicinity flash limit, decametres.
	uint16_t near_distant;            ///< Near distant flash limit, decametres.
    uint16_t far_distant;             ///< Far distant flash limit, decametres.

    // Timing
    struct timespec last_send_time;   ///< CLOCK_MONOTONIC time of the last transmission.
    bool initialized;                 ///< True once init_BTD300_sensor() has filled the struct.

} BTD300_sensor;

/**
 * @brief Command types.
 *
 * For CMD_DIST: "DISTDEF" resets the flash distance limits to the FAA defaults (5, 10, 20, 30 NM),
 * "DIST?" gets the limits, and "DISTx,yyyy" sets limit x (0=OH, 1=V, 2=ND, 3=FD) to yyyy decametres.
 */
typedef enum {
    CMD_UNKNOWN,    ///< Not recognised.
    CMD_RUN,        ///< "RUN" received from the terminal.
    CMD_STOP,       ///< "STOP" received from the terminal.
    CMD_SITE,       ///< "SITE?" received from the terminal.
    CMD_SELF_TEST,  ///< "R?" received from the terminal, transmit Self Test Message.
    CMD_DIST,       ///< "DIST?", "DISTDEF", or "DISTx,yyyy" received.
    CMD_GET_SER     ///< "SN?" get sensor serial number.
} CommandType;

/** @brief One entry of the command lookup table. */
typedef struct {
    const char *name;  ///< Command text.
    CommandType type;  ///< Command it maps to.
	size_t len;        ///< Length of name.
} CommandMap;

/// Builds a CommandMap entry, the length is taken from the string literal.
#define CMD_ENTRY(str, enum_val) { str, enum_val, sizeof(str) - 1 }

/// Command lookup table, searched in order by parse_command().
static const CommandMap cmd_table[] = {
    CMD_ENTRY("RUN",		CMD_RUN),
    CMD_ENTRY("STOP",		CMD_STOP),
    CMD_ENTRY("SN?",		CMD_GET_SER),
    CMD_ENTRY("SITE?",		CMD_SITE),
    CMD_ENTRY("R?",			CMD_SELF_TEST),
    CMD_ENTRY("DIST",		CMD_DIST)
};

/// Number of entries in cmd_table.
#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap))

/** @brief A received command, parsed. */
typedef struct {
    CommandType type;               ///< The command.
    uint8_t sensor_id;              ///< Target sensor ID (0-9), not used by the single-sensor emulator.
    char raw_params[MAX_FORM_STR];  ///< Text after the command name, up to the end of the line.
} ParsedCommand;


/** @brief One DATA line from the input file, parsed. */
typedef struct {
	char data_header[MAX_HEADER_STR];      ///< Message header, "DATA:".
	uint8_t site_id;                       ///< Site (sensor) ID.
	time_t original_epoch;                 ///< Date and time of the line, as an epoch.
	uint8_t number_of_flashes;             ///< The number of flashes on this particular line (0-4).
	uint8_t warning_indicator;             ///< 0, 1, 2 or 3.
	uint8_t warning_flags;                 ///< Warning flags (corona, charged precipitation, proximity).
	char self_test_flags[MAX_SELF_TEST_FLAG]; ///< Self test flags, e.g. "OOOOO".
	time_t flash_epoch_array[MAX_FLASHES]; ///< Date and time of each flash, as an epoch.
	uint8_t time_since_flash_one;          ///< Flash one: 10 millisecond intervals since the flash.
	uint16_t distance_of_flash_one;        ///< Flash one: distance.
	uint16_t direction_of_flash_one;       ///< Flash one: direction in degrees.
	uint8_t time_since_flash_two;          ///< Flash two: 10 millisecond intervals since the flash.
	uint16_t distance_of_flash_two;        ///< Flash two: distance.
	uint16_t direction_of_flash_two;       ///< Flash two: direction in degrees.
	uint8_t time_since_flash_three;        ///< Flash three: 10 millisecond intervals since the flash.
	uint16_t distance_of_flash_three;      ///< Flash three: distance.
	uint16_t direction_of_flash_three;     ///< Flash three: direction in degrees.
	uint8_t time_since_flash_four;         ///< Flash four: 10 millisecond intervals since the flash.
	uint16_t distance_of_flash_four;       ///< Flash four: distance.
	uint16_t direction_of_flash_four;      ///< Flash four: direction in degrees.
} ParsedMessage;

// Function Prototypes

/** @brief Allocates and initialises a sensor with the factory defaults. */
int init_BTD300_sensor(BTD300_sensor **ptr);
/** @brief True if the sensor is in RUN mode and its message interval has elapsed. */
bool BTD300_is_ready_to_send(BTD300_sensor *sensor);
/** @brief Sets one flash distance limit (0=OH, 1=V, 2=ND, 3=FD). */
int set_dist(BTD300_sensor **ptr, int distance_id, int distance);
/** @brief Resets the flash distance limits to the FAA defaults. */
int reset_flash(BTD300_sensor **ptr);
/** @brief Converts DDMMYY and HHMMSS strings to a UTC epoch. */
time_t parse_to_epoch(const char *date_token, const char *time_token);
/** @brief Formats an epoch as a DDMMYY string (buf must hold DATE_STRING bytes). */
void epoch_to_date(time_t epoch, char *buf);
/** @brief Formats an epoch as a HHMMSS string (buf must hold TIME_STRING bytes). */
void epoch_to_time(time_t epoch, char *buf);

#endif
