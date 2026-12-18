/**
 * @file      hc2a_utils.h
 * @author    Bruce Dearing
 * @date      04/08/2026
 * @version   1.1
 * @brief     Structures and prototypes for Rotronic HC2A-S3 RH/Temperature sensor emulation.
 *
 * @details   Declares the sensor state structure, the command table used to
 *            translate received text into a #CommandType, the message structure
 *            filled from the data file, and the trend-indicator helper.
 *
 *            Implemented in hc2a_utils.c and used by tmp_rh_listen.c.
 *
 * @par Mods
 *   - 04/08/2026 1.0 Initial version.
 *   - 18/12/2026 1.1 Added `last_sample` to #trend_tracker_t so the trend is
 *                    sampled on a clock rather than once per poll; added
 *                    #HC2A_DEFAULT_OUTPUT_RATE_NS; added Doxygen comments.
 */

#ifndef HC2A_UTILS_H
#define HC2A_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

/**
 * @defgroup hc2a_limits HC2A buffer sizes and constants
 * @brief    Sizes of the character fields in #HC2A_sensor and timing constants.
 * @{
 */
#define MAX_FORM_STR 128        /**< Size of the raw parameter buffer in #ParsedCommand. */
#define MAX_SN_LEN 16           /**< Size of the serial number buffer, including the terminating NUL. */
#define MAX_NAME_STR 20         /**< Size of the device name buffer, including the terminating NUL. */
#define MAX_FIRM_VER 10         /**< Size of the firmware version buffer, including the terminating NUL. */
#define NS_PER_SEC 1000000000LL /**< Nanoseconds in one second. */
/** @} */

/**
 * @defgroup hc2a_trend Trend indicator settings
 * @brief    Constants for the `+`, `-`, `=` trend character reported with each value.
 * @details  A sample is stored every #TREND_SAMPLE_INTERVAL_S seconds. Once
 *           #TREND_HISTORY_LEN samples are held, the current value is compared with
 *           the oldest one (about #TREND_WINDOW_S seconds old).
 * @{
 */
#define TREND_SAMPLE_INTERVAL_S 10   /**< Seconds between stored trend samples. */
#define TREND_WINDOW_S          60   /**< Length of the trend window in seconds. */
#define TREND_HISTORY_LEN       (TREND_WINDOW_S / TREND_SAMPLE_INTERVAL_S + 1) /**< Samples held (7). */
#define TREND_THRESHOLD         0.02f /**< Minimum change over the window to report `+` or `-`. */
/** @} */

/**
 * @brief Default continuous output interval: 4 outputs per second (0.25 s), in nanoseconds.
 */
#define HC2A_DEFAULT_OUTPUT_RATE_NS 250000000L

/**
 * @brief Ring buffer used to work out a rising/falling/steady trend character.
 */
typedef struct {
    float  samples[TREND_HISTORY_LEN]; /**< Stored readings, oldest at index @c head once full. */
    size_t head;                       /**< Index that will be written next. */
    size_t count;                      /**< Number of valid samples so far, caps at #TREND_HISTORY_LEN. */
    struct timespec last_sample;       /**< CLOCK_MONOTONIC time the newest sample was stored. */
} trend_tracker_t;

/**
 * @brief Output mode of the emulated probe.
 */
typedef enum {
    SMODE_M1,  /**< Continuous output; the sender thread transmits every @c output_rate. */
    SMODE_M2   /**< ASCII polled; the probe answers only when asked. This is the default. */
} HC2A_SMode;

/**
 * @brief Complete state of one emulated HC2A-S3 probe.
 */
typedef struct {
    /* Identity */
    char unit_ident;     /**< Unit identifier letter, A-F. Default is `F`. */
    uint8_t address;     /**< RS-485 address, 0-99. */
    uint8_t probe_type;  /**< Probe type, 0-3. */
    uint8_t device_type; /**< Device type, 0-255. */
    char serial_number[MAX_SN_LEN];       /**< Serial number string. */
    char device_name[MAX_NAME_STR];       /**< Device name string. */
    char firmware_version[MAX_FIRM_VER];  /**< Firmware version string. */
    /* Configuration */
    HC2A_SMode mode;   /**< Current output mode. */
    long output_rate;  /**< Continuous output interval in nanoseconds (1-10 outputs per second, default 4 per second). */
    /* Timing */
    trend_tracker_t rh_trend;           /**< Trend history for relative humidity. */
    trend_tracker_t temp_trend;         /**< Trend history for temperature. */
    struct timespec last_send_time;     /**< CLOCK_MONOTONIC time of the last continuous transmission. */
    struct timespec sensor_start_time;  /**< CLOCK_MONOTONIC time the sensor was initialised. */
    struct tm sensor_time;              /**< Sensor date and time (UTC) at initialisation. */
    bool initialized;                   /**< True once init_HC2A_sensor() has filled the structure. */
} HC2A_sensor;

/**
 * @brief Commands understood (or reserved) by the emulated probe.
 */
typedef enum {
    CMD_UNKNOWN,    /**< Unrecognised command. */
    CMD_RDD,        /**< `RDD`: read the current values. */
    CMD_REN,        /**< `REN`: change the RS-485 address (not yet implemented). */
    CMD_HCA,        /**< `HCA`: probe adjustment (not yet implemented). */
    CMD_LGC,        /**< `LGC`: data recording function (not yet implemented). */
    CMD_ERD,        /**< `ERD`: read recorded data (not yet implemented). */
    CMD_TID,        /**< `TID`: set date and time (not yet implemented). */
    CMD_HRD         /**< `HRD`: read out data memory (not yet implemented). */
} CommandType;

/**
 * @brief One row of the command lookup table.
 */
typedef struct {
    const char *name;   /**< Command mnemonic, e.g. "RDD". */
    CommandType type;   /**< Command the mnemonic maps to. */
    size_t len;         /**< Length of @c name, so the table can be searched with strncasecmp(). */
} CommandMap;

/**
 * @brief Builds a #CommandMap initialiser, computing the length at compile time.
 * @param str       Command mnemonic string literal.
 * @param enum_val  The #CommandType it maps to.
 */
#define CMD_ENTRY(str, enum_val) { str, enum_val, sizeof(str) - 1 }

/**
 * @brief Table mapping command mnemonics to #CommandType values.
 * @note  Declared static in the header, so each translation unit that includes it gets its own copy.
 */
static const CommandMap cmd_table[] = {
    CMD_ENTRY("RDD",    CMD_RDD),
    CMD_ENTRY("REN",    CMD_REN),
    CMD_ENTRY("HCA",    CMD_HCA),
    CMD_ENTRY("LGC",    CMD_LGC),
    CMD_ENTRY("ERD",    CMD_ERD),
    CMD_ENTRY("TID",    CMD_TID),
    CMD_ENTRY("HRD",    CMD_HRD)
};

/** @brief Number of entries in #cmd_table. */
#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap))

/**
 * @brief Result of parsing one received command line, e.g. `{F00RDD}`.
 */
typedef struct {
    CommandType type;        /**< The command that was recognised, or #CMD_UNKNOWN. */
    char cmd_unit_ident;     /**< Unit identifier letter, upper-cased. 0 if the command used a blank (broadcast) identifier. */
    uint8_t sensor_id;       /**< Target RS-485 address, 0-99. */
    char raw_params[MAX_FORM_STR]; /**< Reserved for command parameters. Currently unused. */
} ParsedCommand;

/**
 * @brief One data record read from the data file.
 * @details File format, one record per line: `RH,RH alarm,Temp,Temp alarm,Alarm byte`.
 */
typedef struct {
    uint8_t msg_address;    /**< Reserved. Currently unused. */
    float rel_humidity;     /**< Relative humidity in %RH. */
    float temperature;      /**< Temperature in degrees C. */
    uint8_t rh_alarm;       /**< Relative humidity alarm status, 0-255. */
    uint8_t temp_alarm;     /**< Temperature alarm status, 0-255. */
    uint8_t alarm_byte;     /**< Combined alarm byte, 0-255. */
} ParsedMessage;

/** @brief Allocates and initialises an HC2A sensor with factory defaults. Full description with the definition in hc2a_utils.c. */
int init_HC2A_sensor(HC2A_sensor **ptr);

/** @brief Tells the sender thread whether a continuous transmission is due. Full description with the definition in hc2a_utils.c. */
bool HC2A_is_ready_to_send(HC2A_sensor *sensor);

/** @brief Records a reading and returns its `+`, `-` or `=` trend character. Full description with the definition in hc2a_utils.c. */
char trend_tracker_update(trend_tracker_t *t, float value);

#endif /* HC2A_UTILS_H */
