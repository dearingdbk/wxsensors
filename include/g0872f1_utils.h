/*
 * File:     g0872f1_utils.h
 * Author:   Bruce Dearing
 * Date:     17/08/2026
 * Version:  1.1
 * Purpose:  Structures and prototypes for Goodrich 0872F1 ice Sensor emulation.
 *
 * Mods:     1.1 - added <pthread.h>/<stddef.h>; SharedState now holds icing flag,
 *                 baseline (F4 calibration) and heater end time; ParsedCommand
 *                 now carries the Z3 de-ice duration.
 */

#ifndef G0872F1_UTILS_H
#define G0872F1_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>
#include <time.h>

#define MAX_FORM_STR 128
#define MAX_MSG_LENGTH 512
#define MAX_SN_LEN 16
#define MAX_NAME_STR 20
#define MAX_FIRM_VER 10
#define MAX_UNIT_STR 50
#define DATE_STRING 7
#define TIME_STRING 7
#define MAX_HEADER_STR 7
#define MAX_SELF_TEST_FLAG 6
#define NS_PER_SEC 1000000000LL
#define BASELINE_HZ 40000.0
#define SLOPE_HZ_PER_MM 259.0  // approximation: 130 Hz / 0.5 mm (== 1 / (0.000152 in/Hz * 25.4 mm/in))
#define DEICE_THRESHOLD_MM 0.5
#define STULL_C1 0.151977
#define STULL_C2 8.313659
#define STULL_C3 1.676331
#define STULL_C4 0.00391838
#define STULL_C5 0.023101
#define STULL_C6 4.686035
#define ILR_COEFF_A (-0.0071)
#define ILR_COEFF_B (-0.1039)
#define ILR_COEFF_C (-0.3904)
#define ILR_COEFF_D ( 0.5545)

typedef enum {
    SMODE_M1,  // Analog mode
    SMODE_M2   // ASCII Polled
} G0872F1_SMode;

// State shared between the simulation tick thread and the receiver thread.
// Everything in here is protected by rwlock.
typedef struct {
    double ice_accum_mm;
    double ilr;
    double precip_rate;        // mm/h liquid-equivalent, from the CSV
    double baseline_hz;        // nominal probe frequency; F4 resets it to BASELINE_HZ
    bool   is_icing;           // freezing precip AND wet-bulb <= 0 C
    struct timespec heater_end;// CLOCK_MONOTONIC; heater is on while now < heater_end
    pthread_rwlock_t rwlock;
} SharedState;

typedef enum {
    PRECIP_NONE = 0,
    PRECIP_RAIN = 1,
    PRECIP_FREEZE = 2,
    PRECIP_ICE = 3,
    PRECIP_SNOW = 4
} Precip_Phase;

typedef struct {
    // Identity
    char unit_ident;     // A-F, default is F.
    uint8_t address;     // 0-99
    uint8_t probe_type;  // 0-3
    uint8_t device_type; // 0-255
    char serial_number[MAX_SN_LEN];
    char device_name[MAX_NAME_STR];
    char firmware_version[MAX_FIRM_VER];
    // Configuration
    G0872F1_SMode mode;
    long output_rate; // 1-10 outputs per second, default is 4 (once every 0.25 seconds) stored as nanoseconds.
    // Timing
    struct timespec last_send_time;
    struct timespec sensor_start_time;
    struct tm sensor_time;
    bool initialized;
} G0872F1_sensor;

// Command type enumeration
typedef enum {
    CMD_UNKNOWN,	// Unrecognized Command
    CMD_Z1, // "Z1" received from the terminal - Send Frequency Data.
    CMD_Z3, // "Z3##" received from the terminal - De-ice strut and probe.
    CMD_Z4, // "Z4" recieved from the terminal - Perform extended diagnostics.
    CMD_F4  // "F4" received from the terminal - Perform Field Calibration.
} CommandType;

typedef struct {
    const char *name;
    CommandType type;
    size_t len;
} CommandMap;

#define CMD_ENTRY(str, enum_val) { str, enum_val, sizeof(str) - 1 }

static const CommandMap cmd_table[] __attribute__((unused)) = {
    CMD_ENTRY("Z1",		CMD_Z1),
    CMD_ENTRY("Z3",    	CMD_Z3),
    CMD_ENTRY("Z4",    	CMD_Z4),
    CMD_ENTRY("F4",    	CMD_F4)
};

#define CMD_TABLE_SIZE (sizeof(cmd_table) / sizeof(CommandMap))

// Parsed command structure
typedef struct {
    CommandType type;
    char cmd_unit_ident;
    uint8_t sensor_id;      // Target sensor ID (A-Z)
    uint8_t deice_seconds;  // Z3## duration, 1-60
    char raw_params[MAX_FORM_STR];
} ParsedCommand;


// Parsed message structure
typedef struct {
    double rel_humidity;
    double temperature;
    Precip_Phase msg_phase;
    double precip_rate;
    double wb_temp;
    bool is_icing;
    double ilr;
} ParsedMessage;

// Function Prototypes
double wet_bulb_temp_c(double temp_c, double rh_pct);
int init_G0872F1_sensor(G0872F1_sensor **ptr);
bool G0872F1_is_ready_to_send(G0872F1_sensor *sensor);
float generate_jitter(void);
double get_ilr(double wet_bulb_temp);
#endif
