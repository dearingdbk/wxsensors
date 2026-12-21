/**
 * @file      skyvue8_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Structures and prototypes for Campbell Scientific SkyVue8 emulation.
 *
 * @par Modification history
 *           21/12/2026 - Doxygen comments, \<stddef.h\> added (size_t), typo fixes.
 */

#ifndef SKYVUE8_UTILS_H
#define SKYVUE8_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#define MAX_FORM_STR 128    ///< Size of the raw parameter string of a command.
#define MAX_ADDR_LEN 4      ///< Size of an address string.
#define MAX_SN_LEN 16       ///< Size of the serial number string, including the NUL.
#define MAX_SV_LEN 4        ///< Size used for the software version string in messages, including the NUL.
#define MAX_PROD_NAME 10    ///< Size of the product name string.
#define MAX_BATCH_NUM 64    ///< Size of the batch number string.
#define MAX_LITERAL_SIZE 30 ///< Unused.
#define MAX_FORM_ITEMS 50   ///< Unused.
#define MAX_INTV_STR 16     ///< Unused.
#define MAX_DATE_STR 11     ///< Size of the date string "yyyy/mm/dd" plus the NUL.
#define MAX_TIME_STR 10     ///< Size of the time string "hh:mm:ss" plus the NUL.
#define MAX_UNIT_STR 32     ///< Unused.
#define MAX_HEIGHT_STR 6    ///< Size of a cloud height string, 5 characters plus the NUL.
#define SECONDS_IN_MIN 60   ///< Seconds in a minute.
#define SECONDS_IN_HOUR 3600 ///< Seconds in an hour.
#define SECONDS_IN_DAY 86400 ///< Seconds in a day.


/** @brief Output mode of the sensor. */
typedef enum {
    SMODE_STOP,  ///< No output
    SMODE_POLL,  ///< Output only on SEND
    SMODE_RUN,  ///< Continuous output on startup
    SMODE_SEND  ///< Output once on startup, then STOP
} Skyvue8_SMode;

/** @brief Message IDs: 1-4 Campbell Scientific, 101-112 CL31, 113-114 CT25K. Only 001 is implemented. */
typedef enum {
    MSG_000 = 0,  ///< No Message
    MSG_001 = 1,  ///< No Profile / No Sky Condition
    MSG_002 = 2,  ///< Profile / No Sky Condition
    MSG_003 = 3,  ///< No Profile / Sky Condition
    MSG_004 = 4,  ///< Default
    MSG_101 = 101,  ///< CL31 MSG 1 - 770 range bins 10 m resolution
    MSG_102 = 102,  ///< CL31 MSG 1 - 385 range bins 20 m resolution
    MSG_103 = 103,  ///< CL31 MSG 1 - 1500 range bins 5 m resolution
    MSG_104 = 104,  ///< CL31 MSG 1 - 770 range bins 5 m resolution
    MSG_105 = 105,  ///< CL31 MSG 1 - No Profile
    MSG_106 = 106,  ///< CL31 MSG 1 - 2048 range bins 5 m resolution
    MSG_107 = 107,  ///< CL31 MSG 2 - 770 range bins 10 m resolution
    MSG_108 = 108,  ///< CL31 MSG 2 - 385 range bins 20 m resolution
    MSG_109 = 109,  ///< CL31 MSG 2 - 1500 range bins 5 m resolution
    MSG_110 = 110,  ///< CL31 MSG 2 - 770 range bins 5 m resolution
    MSG_111 = 111,  ///< CL31 MSG 2 - No Profile
    MSG_112 = 112,  ///< CL31 MSG 2 - 2048 range bins 5 m resolution
    MSG_113 = 113,  ///< CT25K MSG 1
    MSG_114 = 114  ///< CT25K MSG 6
} Skyvue8_MessageID;

/** @brief Serial interface mode. */
typedef enum {
    RS232_FULL = 0,
    RS232_HALF = 1,
    RS485_FULL = 2,
    RS485_HALF = 3,
    RESERVED = 4,
    RS422_FULL = 5
} Skyvue8_SerialMode;

/** @brief Data bits. */
typedef enum {
    DATA_8 = 8,  ///< 8 bit // Default
    DATA_7 = 7  ///< 7 bit
} DataFormat;


/** @brief Stop bits. */
typedef enum {
    STOP_1 = 1,  ///< 1 bit // Default
    STOP_2 = 2  ///< 2 bit
} StopBits;

/** @brief Parity. */
typedef enum {
    EVEN = 'E',
    ODD = 'O',
    NONE = 'N' // Default
} ParityFormat;


/** @brief Baud rate codes used by the SERIAL command. */
typedef enum {
    BAUD_300 = 0,
    BAUD_600 = 1,
    BAUD_1200 = 2,
    BAUD_2400 = 3,
    BAUD_4800 = 4,
    BAUD_9600 = 5,
    BAUD_19200 = 6,
    BAUD_38400 = 7,
    BAUD_57600 = 8,
    BAUD_76800 = 9,
    BAUD_115200 = 10  ///< Default
} BaudRateCode;


/** @brief Maps a baud rate to its code. */
typedef struct {
    const uint32_t baud_num;  ///< Baud rate in bits per second.
    BaudRateCode code;  ///< Matching baud rate code.
} BaudCodeMap;

/// Baud rates and their codes.
static const BaudCodeMap baud_table[] = {
    {300,         BAUD_300},
    {600,         BAUD_600},
    {1200,         BAUD_1200},
    {2400,         BAUD_2400},
    {4800,         BAUD_4800},
    {9600,         BAUD_9600},
    {19200,     BAUD_19200},
    {38400,     BAUD_38400},
    {57600,     BAUD_57600},
    {76800,        BAUD_76800},
    {115200,     BAUD_115200}
};

/** @brief State of the emulated SkyVue8 sensor. */
typedef struct {
    // Identity
    char serial_number[MAX_SN_LEN];  ///< Serial number string.
    char product_name[MAX_PROD_NAME];  ///< Product name string.
    char software_version[12];  ///< Operating system version string, i.e. "004".
    char address;  ///< Sensor Identification Number 0-9, a-z, or A-Z.
    char batch_num[MAX_BATCH_NUM];  ///< Batch number string.

    // Configuration
    Skyvue8_SMode mode;  ///< Output mode.
    uint16_t send_delay;  ///< ms
    char date_string[MAX_DATE_STR];  ///< Date, "yyyy/mm/dd".
    char time_string[MAX_TIME_STR];  ///< Time, "hh:mm:ss".

    // Communication
    BaudRateCode baud;  ///< Baud rate code.
    ParityFormat parity;  ///< Parity.
    DataFormat data_f;  ///< Data bits.
    StopBits stop_b;  ///< Stop bits.
    Skyvue8_SerialMode smode;  ///< Serial interface mode.
    uint16_t measurement_period;  ///< 0, or 2-600 seconds  - 0 is polled.
    uint16_t message_interval;  ///< 0, or 2-600 seconds - 0 is polled.

    // Timing
    struct timespec last_send_time;  ///< Time of the last transmission (CLOCK_MONOTONIC).
    bool initialized;  ///< true once init_skyvue8_sensor() has run.
} skyvue8_sensor;


// Command type enumeration
/** @brief Commands the emulator recognises, plus error results. */
typedef enum {
    CMD_UNKNOWN,
// General Commands
    CMD_POLL,
// Error responses
    CMD_ERROR,  ///< General error
    CMD_INVALID_CRC,  ///< CRC check failed
    CMD_INVALID_ID,  ///< Sensor ID mismatch
    CMD_INVALID_FORMAT  ///< Command format error
} CommandType;

/** @brief Maps a command name to its CommandType. */
typedef struct {
    const char *name;  ///< Command name, i.e. "POLL".
    CommandType type;  ///< Command type for that name.
    size_t len;  ///< Length of name.
} CommandMap;

/// Builds a CommandMap entry, the length is taken from the string.
#define CMD_ENTRY(str, enum_val) { str, enum_val, sizeof(str) - 1 }

/// Commands recognised by parse_command().
static const CommandMap cmd_table[] = {
    CMD_ENTRY("POLL",     CMD_POLL)
};

/// Number of entries in cmd_table.
#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap))

// Parsed command structure
/** @brief A parsed command line. */
typedef struct {
    CommandType type;  ///< The parsed command type.
    uint8_t sensor_id;  ///< Target sensor ID (0-9)
    bool crc_valid;  ///< true if the received CRC matched. Reserved, not used yet.
    uint16_t received_crc;  ///< CRC received with the command. Reserved, not used yet.
    uint16_t calculated_crc;  ///< CRC calculated for the command. Reserved, not used yet.
    char raw_params[MAX_FORM_STR];  ///< Everything after the command name, up to CR/LF.
    union {

        struct {

        } poll_params;

        struct {

        } unit_params;

    } params;  ///< Command parameters. Reserved, the structs are empty.
} ParsedCommand;


/** @brief Sensor error flag. */
typedef enum {
    IS_ERROR = 1,
    NO_ERROR = 0
} SensorError;


// Parsed message structure
/** @brief The fields of one data file line, ready to be formatted into a message. */
typedef struct {
    char detection_status;  ///< Detection status character, 0-6.
    char alarm_status;  ///< Alarm status character.
    uint8_t win_trans_per;  ///< Window transmission, percent.
    // Cloud Heights
    char first_height[MAX_HEIGHT_STR];  ///< First cloud height text, or ///// for none.
    char second_height[MAX_HEIGHT_STR];  ///< Second cloud height text.
    char third_height[MAX_HEIGHT_STR];  ///< Third cloud height text.
    char fourth_height[MAX_HEIGHT_STR];  ///< Fourth cloud height text.
    // Alarm Words
    uint16_t most_sig_alarm;  ///< Most significant alarm word.
    uint16_t middle_sig_alarm;  ///< Middle alarm word.
    uint16_t least_sig_alarm;  ///< Least significant alarm word.
    uint8_t sensor_id;  ///< Sensor ID given in the POLL command.
    uint8_t message_id;  ///< Message ID to send, see Skyvue8_MessageID.
} ParsedMessage;

/** @brief Allocates a sensor with factory defaults (see skyvue8_utils.c). */
int init_skyvue8_sensor(skyvue8_sensor **ptr);
/** @brief True when the message interval has elapsed in RUN mode (see skyvue8_utils.c). */
bool skyvue8_is_ready_to_send(skyvue8_sensor *sensor);

#endif
