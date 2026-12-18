/**
 * @file      hc2a_utils.c
 * @author    Bruce Dearing
 * @date      16/01/2026
 * @version   1.1
 * @brief     Implementation of HC2A HygroClip Relative Humidity and Temperature Sensor specific logic.
 *
 * @par Mods
 *   - 16/01/2026 1.0 Initial version.
 *   - 18/12/2026 1.1 init_HC2A_sensor() zero-fills the structure and sets a default
 *                    output rate; HC2A_is_ready_to_send() now honours output_rate and
 *                    is false in polled mode; trend samples are taken on a 10 s clock
 *                    instead of once per poll; added Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "crc_utils.h"
#include "hc2a_utils.h"


/**
 * @brief   Allocates an HC2A sensor structure and sets every member to its factory default.
 *
 * @param[out] ptr  Receives the address of the allocated structure.
 *
 * @return  0 on success, -1 if @p ptr is NULL or memory allocation fails.
 *
 * @pre     @p ptr points to a pointer variable that is not currently holding an allocation.
 * @post    On success `*ptr` points to a zero-filled, populated structure that the caller must free().
 *          On failure `*ptr` is set to NULL.
 *
 * @note    Uses CLOCK_MONOTONIC for thread timing and UTC (gmtime_r) for the initial date.
 */
int init_HC2A_sensor(HC2A_sensor **ptr) {
    if (!ptr) return -1;
    *ptr = calloc(1, sizeof(HC2A_sensor));  // calloc: every member, including output_rate, starts defined.
    if (!*ptr) return -1;
    HC2A_sensor *s = *ptr;
    // Identity
    s->address = 0;
    s->unit_ident = 'F';
    // Configuration
    s->mode = SMODE_M2;
    s->output_rate = HC2A_DEFAULT_OUTPUT_RATE_NS;
    s->probe_type = 1; // 1 = digital probe, 2 = analog probe, 3 = pressure probe.
    s->device_type = 20;
    strncpy(s->serial_number, "0025036130", MAX_SN_LEN - 1);
    s->serial_number[MAX_SN_LEN - 1] = '\0';
    strncpy(s->device_name, "HC2A", MAX_NAME_STR - 1);
    s->device_name[MAX_NAME_STR - 1] = '\0';
    strncpy(s->firmware_version, "V1.2-1", MAX_FIRM_VER - 1);
    s->firmware_version[MAX_FIRM_VER - 1] = '\0';
    memset(&s->temp_trend, 0, sizeof(s->temp_trend));
    memset(&s->rh_trend, 0, sizeof(s->rh_trend));
    // Timing
    time_t now;
    time(&now); // Get our current epoch time.
    gmtime_r(&now, &s->sensor_time); // Store current epoch time in our tm struct.
    clock_gettime(CLOCK_MONOTONIC, &s->last_send_time); // timespec time, for when the sensor sent last message.
    clock_gettime(CLOCK_MONOTONIC, &s->sensor_start_time); // timespec time for when the sensor initialized.
    s->initialized = true;
    return 0;
}

/**
 * @brief   Determines whether the sender thread should transmit a continuous message now.
 *
 * @param[in] sensor  Sensor structure holding the mode, output rate and last send time.
 *
 * @return  true if the sensor is in #SMODE_M1 and at least @c output_rate nanoseconds have
 *          passed since @c last_send_time; false in #SMODE_M2 (polled), or if @p sensor is NULL.
 *
 * @pre     `sensor->last_send_time` was set from CLOCK_MONOTONIC.
 *
 * @note    CLOCK_MONOTONIC keeps the timing correct if the system real-time clock is adjusted.
 *          If @c output_rate is zero or negative, #HC2A_DEFAULT_OUTPUT_RATE_NS is used.
 *          The caller must hold whatever lock protects @p sensor.
 */
bool HC2A_is_ready_to_send(HC2A_sensor *sensor) {
    if (!sensor) return false;
    if (sensor->mode != SMODE_M1) return false; // Polled mode only answers requests; it never transmits on its own.

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long long elapsed_ns = (long long)(now.tv_sec - sensor->last_send_time.tv_sec) * NS_PER_SEC
                         + (long long)(now.tv_nsec - sensor->last_send_time.tv_nsec);
    long long rate_ns = (sensor->output_rate > 0) ? sensor->output_rate : HC2A_DEFAULT_OUTPUT_RATE_NS;
    return elapsed_ns >= rate_ns;
}


/**
 * @brief   Records a reading in a trend history and returns the trend character for it.
 *
 * @param[in,out] t      Trend history to update. If NULL the function returns `=`.
 * @param[in]     value  Current reading.
 *
 * @return  `+` if @p value is more than #TREND_THRESHOLD above the oldest stored sample,
 *          `-` if it is more than #TREND_THRESHOLD below it, otherwise `=`.
 *          Always `=` until #TREND_HISTORY_LEN samples have been stored (about #TREND_WINDOW_S seconds).
 *
 * @note    A sample is stored only when no sample has been stored yet, or at least
 *          #TREND_SAMPLE_INTERVAL_S seconds have passed since the last one. Polling more
 *          often than that does not shorten the trend window.
 *          Because the baseline is only replaced at each stored sample, it is between
 *          #TREND_WINDOW_S and #TREND_WINDOW_S + #TREND_SAMPLE_INTERVAL_S seconds old when used.
 *          The caller must serialise access to @p t.
 */
char trend_tracker_update(trend_tracker_t *t, float value)
{
    char trend = '=';
    if (!t) return trend;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    if (t->count == TREND_HISTORY_LEN) {
        // Buffer is full: the slot about to be overwritten holds the oldest reading.
        float baseline = t->samples[t->head];
        float delta = value - baseline;

        if (delta > TREND_THRESHOLD) {
            trend = '+';
        } else if (delta < -TREND_THRESHOLD) {
            trend = '-';
        }
    }
    // else: fewer than 60s of history so far, stay at '='

    long long since_last_ns = (long long)(now.tv_sec - t->last_sample.tv_sec) * NS_PER_SEC
                            + (long long)(now.tv_nsec - t->last_sample.tv_nsec);
    if (t->count == 0 || since_last_ns >= (long long)TREND_SAMPLE_INTERVAL_S * NS_PER_SEC) {
        t->samples[t->head] = value;
        t->head = (t->head + 1) % TREND_HISTORY_LEN;
        if (t->count < TREND_HISTORY_LEN) {
            t->count++;
        }
        t->last_sample = now;
    }

    return trend;
}
