/**
 * @file      g0872f1_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Structures and prototypes for Goodrich 0872F1 ice Sensor emulation.
 *
 * @par Modification history
 *            1.1 - added pthread.h / stddef.h; SharedState now holds icing flag, baseline (F4 calibration) and heater
 *                  end time; ParsedCommand now carries the Z3 de-ice duration.
 */

#ifndef G0872F1_UTILS_H
#define G0872F1_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>
#include <time.h>

#define MAX_FORM_STR 128            ///< Size of a command argument string.
#define MAX_MSG_LENGTH 512          ///< Size of a message build buffer.
#define MAX_SN_LEN 16               ///< Size of the serial number string.
#define MAX_NAME_STR 20             ///< Size of the device name string.
#define MAX_FIRM_VER 10             ///< Size of the firmware version string.
#define MAX_UNIT_STR 50             ///< Size of a unit string.
#define DATE_STRING 7               ///< Date string size.
#define TIME_STRING 7               ///< Time string size.
#define MAX_HEADER_STR 7            ///< Header string size.
#define MAX_SELF_TEST_FLAG 6        ///< Self test flag string size.
#define NS_PER_SEC 1000000000LL     ///< Nanoseconds in a second.
#define BASELINE_HZ 40000.0         ///< Nominal probe frequency, Hz.
#define SLOPE_HZ_PER_MM 259.0       ///< Probe frequency drop per mm of ice. Approximation: 130 Hz / 0.5 mm (1 / (0.000152 in/Hz * 25.4 mm/in)).
#define DEICE_THRESHOLD_MM 0.5      ///< Ice thickness that starts an automatic de-ice cycle (currently disabled in ice.c).
#define STULL_C1 0.151977           ///< Stull wet-bulb coefficient 1.
#define STULL_C2 8.313659           ///< Stull wet-bulb coefficient 2.
#define STULL_C3 1.676331           ///< Stull wet-bulb coefficient 3.
#define STULL_C4 0.00391838         ///< Stull wet-bulb coefficient 4.
#define STULL_C5 0.023101           ///< Stull wet-bulb coefficient 5.
#define STULL_C6 4.686035           ///< Stull wet-bulb coefficient 6.
#define ILR_COEFF_A (-0.0071)       ///< Ice-liquid ratio cubic coefficient (wet-bulb cubed).
#define ILR_COEFF_B (-0.1039)       ///< Ice-liquid ratio cubic coefficient (wet-bulb squared).
#define ILR_COEFF_C (-0.3904)       ///< Ice-liquid ratio cubic coefficient (wet-bulb).
#define ILR_COEFF_D ( 0.5545)       ///< Ice-liquid ratio constant.

/// Output mode of the sensor.
typedef enum {
    SMODE_M1,  ///< Analog mode.
    SMODE_M2   ///< ASCII polled.
} G0872F1_SMode;

/// State shared between the simulation tick thread and the receiver thread. Everything in here is protected by rwlock.
typedef struct {
    double ice_accum_mm;       ///< Ice thickness on the probe, mm.
    double ilr;                ///< Current ice-liquid ratio.
    double precip_rate;        ///< Precipitation rate, mm/h liquid-equivalent, from the CSV.
    double baseline_hz;        ///< Nominal probe frequency; F4 resets it to BASELINE_HZ.
    bool   is_icing;           ///< Freezing precipitation AND wet-bulb <= 0 C.
    struct timespec heater_end;///< CLOCK_MONOTONIC; the heater is on while now < heater_end.
    pthread_rwlock_t rwlock;   ///< Protects every field of this structure.
} SharedState;

/// Precipitation phase code in the CSV.
typedef enum {
    PRECIP_NONE = 0,    ///< No precipitation.
    PRECIP_RAIN = 1,    ///< Rain.
    PRECIP_FREEZE = 2,  ///< Freezing rain.
    PRECIP_ICE = 3,     ///< Ice.
    PRECIP_SNOW = 4     ///< Snow.
} Precip_Phase;

/// Identity and settings of the emulated 0872F1.
typedef struct {
    char unit_ident;     ///< A-F, default is F.
    uint8_t address;     ///< 0-99.
    uint8_t probe_type;  ///< 0-3 (carried over from the HC2A, unused).
    uint8_t device_type; ///< 0-255 (carried over from the HC2A, unused).
    char serial_number[MAX_SN_LEN];       ///< Serial number.
    char device_name[MAX_NAME_STR];       ///< Device name.
    char firmware_version[MAX_FIRM_VER];  ///< Firmware version.
    G0872F1_SMode mode;  ///< Output mode.
    long output_rate;    ///< Outputs per second 1-10 (default 4, every 0.25 s) stored as nanoseconds. Unused.
    struct timespec last_send_time;       ///< CLOCK_MONOTONIC time of the last send.
    struct timespec sensor_start_time;    ///< CLOCK_MONOTONIC time of start.
    struct tm sensor_time;                ///< Sensor clock.
    bool initialized;    ///< Set once init_G0872F1_sensor() has filled the structure.
} G0872F1_sensor;

/// Commands the sensor understands.
typedef enum {
    CMD_UNKNOWN,	///< Unrecognized command.
    CMD_Z1, ///< "Z1" received from the terminal - send frequency data.
    CMD_Z3, ///< "Z3##" received from the terminal - de-ice strut and probe.
    CMD_Z4, ///< "Z4" received from the terminal - perform extended diagnostics.
    CMD_F4  ///< "F4" received from the terminal - perform field calibration.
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

/// @cond INTERNAL
static const CommandMap cmd_table[] __attribute__((unused)) = {
    CMD_ENTRY("Z1",		CMD_Z1),
    CMD_ENTRY("Z3",    	CMD_Z3),
    CMD_ENTRY("Z4",    	CMD_Z4),
    CMD_ENTRY("F4",    	CMD_F4)
};

#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap)) // Number of rows in cmd_table (unused, ice.c matches commands in parse_command()).
/// @endcond

/// A received command.
typedef struct {
    CommandType type;       ///< The command.
    char cmd_unit_ident;    ///< Unit identifier (unused).
    uint8_t sensor_id;      ///< Target sensor ID, A-Z (unused).
    uint8_t deice_seconds;  ///< Z3## duration, 1-60.
    char raw_params[MAX_FORM_STR]; ///< Text after the command (unused).
} ParsedCommand;

/// One parsed CSV weather row with the values derived from it.
typedef struct {
    double rel_humidity;     ///< Relative humidity, percent.
    double temperature;      ///< Air temperature, degrees C.
    Precip_Phase msg_phase;  ///< Precipitation phase.
    double precip_rate;      ///< Precipitation rate, mm/h.
    double wb_temp;          ///< Derived wet-bulb temperature, degrees C.
    bool is_icing;           ///< Derived: freezing rain with a wet-bulb at or below 0 C.
    double ilr;              ///< Derived ice-liquid ratio.
} ParsedMessage;

/** @brief Wet-bulb temperature from dry-bulb and RH (Stull 2011). */
double wet_bulb_temp_c(double temp_c, double rh_pct);
/** @brief Allocate and default a sensor. */
int init_G0872F1_sensor(G0872F1_sensor **ptr);
/** @brief Legacy, true for the polled and analog modes. */
bool G0872F1_is_ready_to_send(G0872F1_sensor *sensor);
/** @brief Random probe frequency jitter, +/-30 Hz. */
float generate_jitter(void);
/** @brief Ice-liquid ratio for a wet-bulb temperature. */
double get_ilr(double wet_bulb_temp);
#endif
