/**
 * @file      atmosvue30_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Implementation of AtmosVUE 30 Aviation Weather System emulation utilities.
 *
 * Sensor initialisation, the name tables and the continuous-mode timing check.
 *
 * @par Modification history
 *           21/12/2026 - init_av30_sensor() zeroes the struct (malloc left factory_dw_emitter and
 *                        factory_dw_detector uninitialised) and checks ptr for NULL, Doxygen comments.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <regex.h>
#include <time.h>
#include <ctype.h>
#include "atmosvue30_utils.h"
#include <math.h>

#define MAX_TOKENS 32 ///< Unused.
#define DT_STRING 7   ///< Unused.

/// Message format names, indexed by MessageFormat.
const char* message_format_names[15] = {
    "Basic", "Partial", "Full",
    "Basic SYNOP", "Partial SYNOP", "Full SYNOP",
    "Basic METAR", "Partial METAR", "Full METAR",
    "Generic Basic SYNOP", "Generic Partial SYNOP", "Generic Full SYNOP",
    "Custom", "Vaisala FD12", "RVR Output"
};

/// SYNOP code descriptions (subset), indexed by code.
const char* synop_codes[90] = {
    [0] = "No significant weather",
    [4] = "Haze/smoke/dust (vis >= 1km)",
    [5] = "Haze/smoke/dust (vis < 1km)",
    [10] = "Mist",
    [20] = "Fog (past hour)",
    [30] = "Fog",
    [40] = "Precipitation",
    [50] = "Drizzle",
    [51] = "Drizzle: slight",
    [60] = "Rain",
    [61] = "Rain: slight",
    [70] = "Snow",
    [71] = "Snow: slight",
    [80] = "Shower(s)",
    [89] = "Hail"
};

/// METAR codes.
const char* metar_codes[20] = {
    "NSW", "UP", "HZ", "BR", "FG", "DZ", "RA", "SN", "SG", "PL",
    "FZBR", "FZFG", "FZDZ", "FZRA", "-DZ", "+DZ", "-RA", "+RA", "-SN", "+SN"
};

/**
 * @brief Allocates an AtmosVUE 30 sensor and sets its defaults.
 *
 * Defaults: serial number "32000", sensor ID 0, polling mode, message format 14 (RVR output), 38400 baud,
 * 1-minute averaging, 60 s continuous interval, CRC checking on. last_send_time is set to now, so a sensor
 * switched to continuous mode waits one interval before its first scheduled send.
 *
 * @param[out] ptr Receives the allocated sensor. Must be freed by the caller.
 * @return 0 on success, -1 if ptr is NULL or the memory could not be allocated.
 */
int init_av30_sensor(av30_sensor **ptr) {
    if (ptr == NULL) return -1;
    av30_sensor *sensor = (av30_sensor *)calloc(1, sizeof(av30_sensor)); // calloc, so fields not set below (i.e. factory_dw_emitter) start at zero.
    if (!sensor) return -1;

    strncpy(sensor->serial_number, "32000", MAX_SERIAL_STR - 1);
    sensor->serial_number[MAX_SERIAL_STR - 1] = '\0';
    strncpy(sensor->model_number, "AtmosVUE 30", MAX_MODEL_NUM - 1);
    sensor->model_number[MAX_MODEL_NUM - 1] = '\0';
    sensor->sensor_id = 0;

    sensor->visibility = 10000;
    sensor->visibility_units = UNITS_METRES;
    sensor->mor_format = MOR_FORMAT_TMOR;
    sensor->extinction_coeff = 0.3;
    sensor->present_weather.synop_code = 0;
    strcpy(sensor->present_weather.metar_code, "NSW");
    strcpy(sensor->present_weather.nws_code, "");
    sensor->present_weather.particle_count = 0.0;
    sensor->present_weather.intensity = 0.0;
    sensor->present_weather.accumulation = 0.0;

    sensor->blm.luminance = 25.7;
    sensor->blm.status = STATUS_NO_FAULT;
    sensor->blm.is_night = false;
    sensor->blm.units = 1;
    sensor->blm.heater_on = false;
    sensor->blm.window_contamination = 0.0;

    sensor->hv.temperature = 24.5;
    sensor->hv.relative_humidity = 33.0;
    sensor->hv.wet_bulb_temp = 0.0;
    sensor->hv.sensor_connected = true;
    sensor->hv.status = STATUS_NO_FAULT;

    sensor->internal_temperature = 25.0;

    sensor->message_format = MSG_RVR_OUTPUT;
    sensor->mode = MODE_POLLING;
    sensor->continuous_interval = 60;
    sensor->averaging_period = AVG_1_MINUTE;
    sensor->sample_timing = 1;

    sensor->comm_type = COMM_RS232;
    sensor->baud_rate = BAUD_38400;
    sensor->data_format = DATA_8N1;
    sensor->crc_checking_enabled = true;

    sensor->dew_heater_override = false;
    sensor->hood_heater_override = false;
    sensor->dew_heater_on = false;
    sensor->hood_heater_on = false;

    sensor->dirty_window_compensation = false;
    sensor->power_down_voltage = 7.0;
    sensor->rh_threshold = 80;

    sensor->system_status = STATUS_NO_FAULT;
    memset(&sensor->system_alarms, 0, sizeof(SystemAlarms));

    sensor->user_alarms.alarm1_set = true;
    sensor->user_alarms.alarm1_active = true;
    sensor->user_alarms.alarm1_distance = 1000;
    sensor->user_alarms.alarm2_set = true;
    sensor->user_alarms.alarm2_active = false;
    sensor->user_alarms.alarm2_distance = 15000;

    sensor->calibration.user_gain = 1.0;
    sensor->calibration.user_offset = 0.0;
    sensor->calibration.factory_gain = 1.0;
    sensor->calibration.factory_offset = 0.0;
    sensor->calibration.dirty_window_emitter = 0.0;
    sensor->calibration.dirty_window_detector = 0.0;
    strcpy(sensor->calibration.calibration_disk_sn, "2000");
    sensor->calibration.calibration_disk_exco = 23.7;

    sensor->custom_msg_bits = 0x121C;

	// This will set last_send_time to current time, the sensor will then wait the continuous_interval time to send data.
	// If it should start sending data the first time immediately, comment out this line, and uncomment out the two lines below.
    clock_gettime(CLOCK_MONOTONIC, &sensor->last_send_time);
	// sensor->last_send_time.tv_sec = 0;
	// sensor->last_send_time.tv_nsec = 0;
    sensor->initialized = true;
    sensor->first_minute_elapsed = true;

    *ptr = sensor;
    return 0;
}

/**
 * @brief Checks whether the continuous interval has elapsed since the last transmission.
 *
 * Uses CLOCK_MONOTONIC. The test is on whole elapsed seconds, so it can pass a fraction of a second early.
 *
 * @param[in] sensor The sensor to check.
 * @return true if the sensor is in continuous mode and continuous_interval seconds have passed since
 *         last_send_time; false otherwise, or if sensor is NULL.
 * @note The caller must hold the lock that protects the sensor.
 */
bool av30_is_ready_to_send(av30_sensor *sensor) {
    if (!sensor || sensor->mode != MODE_CONTINUOUS) return false;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    // Calculate elapsed time in seconds and nanoseconds separately
    long seconds = now.tv_sec - sensor->last_send_time.tv_sec;
    long nanoseconds = now.tv_nsec - sensor->last_send_time.tv_nsec;

    // Normalize nanoseconds if now.tv_nsec was less than last_send_time.tv_nsec
    if (nanoseconds < 0) {
        seconds -= 1;
        nanoseconds += 1000000000L;
    }

    // Return true if the elapsed seconds meet or exceed the interval.
    // Ignore the remaining nanoseconds to allow for tiny scheduling delays.
    return (seconds >= (long)sensor->continuous_interval);
}
