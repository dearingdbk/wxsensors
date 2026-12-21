/**
 * @file      g0872f1_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Implementation of Goodrich 0872F1 Ice Detector specific logic (sensor init, Stull wet-bulb temperature,
 *            ice-liquid ratio).
 *
 * @note      Needs -lm (atan, sqrt), e.g. gcc ... ice.c g0872f1_utils.c ... -lm -lpthread
 *
 * @par Modification history
 *            21/12/2026 - init checks its argument, Doxygen comments.
 */

/// @cond INTERNAL
#define _POSIX_C_SOURCE 200809L   // gmtime_r / clock_gettime under -std=c11
/// @endcond

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "crc_utils.h"
#include "g0872f1_utils.h"

#define STULL_RH_MIN_PCT   5.0   ///< Stull (2011) lower RH limit of validity, percent.
#define STULL_RH_MAX_PCT  99.0   ///< Stull (2011) upper RH limit of validity, percent.

/**
 * @brief Allocates a sensor and sets its default identity.
 *
 * Zero initialised (calloc), so fields not set here (e.g. output_rate) are 0. Defaults: unit F, address 0, ASCII
 * polled mode, serial 0025036130, name G0872F1. The sensor clock starts at the current UTC time of day.
 *
 * @param[out] ptr Receives the new sensor. Must be freed by the caller.
 * @retval 0  Success.
 * @retval -1 ptr is NULL or the allocation failed.
 *
 * @todo probe_type, device_type, serial number and firmware were carried over from the HC2A and mean nothing for the 0872F1.
 */
int init_G0872F1_sensor(G0872F1_sensor **ptr) {
    if (ptr == NULL) return -1;
    *ptr = calloc(1, sizeof(G0872F1_sensor));
    if (!*ptr) return -1;
    G0872F1_sensor *s = *ptr;
    // Identity
    s->address = 0;
    s->unit_ident = 'F';
    // Configuration
    s->mode = SMODE_M2;          // ASCII polled
    // TODO: probe_type / device_type / serial / firmware below were carried over from the HC2A
    //       and don't mean anything for the 0872F1. Replace or drop.
    s->probe_type = 1;
    s->device_type = 20;
    strncpy(s->serial_number, "0025036130", MAX_SN_LEN - 1);
    s->serial_number[MAX_SN_LEN - 1] = '\0';
    strncpy(s->device_name, "G0872F1", MAX_NAME_STR - 1);
    s->device_name[MAX_NAME_STR - 1] = '\0';
    strncpy(s->firmware_version, "V1.2-1", MAX_FIRM_VER - 1);
    s->firmware_version[MAX_FIRM_VER - 1] = '\0';
    // Timing
    time_t now;
    time(&now);
    gmtime_r(&now, &s->sensor_time);
    clock_gettime(CLOCK_MONOTONIC, &s->last_send_time);
    clock_gettime(CLOCK_MONOTONIC, &s->sensor_start_time);
    s->initialized = true;
    return 0;
}

/**
 * @brief Legacy from the continuously sending sensors, no longer called by ice.c.
 *
 * Kept so the prototype in the header still links.
 *
 * @param[in] sensor The sensor.
 * @return true for SMODE_M1 and SMODE_M2, false otherwise or for a NULL sensor.
 */
bool G0872F1_is_ready_to_send(G0872F1_sensor *sensor) {
    if (!sensor) return false;
    if (sensor->mode == SMODE_M1) return true;
    if (sensor->mode == SMODE_M2) return true;
    return false;
}

/**
 * @brief Wet-bulb temperature from dry-bulb temperature and RH (Stull 2011).
 *
 * Stull is stated valid for RH 5-99 % and -20 to 50 degrees C. RH is clamped to that range and the result is capped
 * at the dry-bulb temperature, since wet-bulb cannot exceed it. Temperature is not clamped; below -20 C the result
 * is an extrapolation, which is harmless for icing as wet-bulb is then far below 0.
 *
 * @param[in] temp_c Dry-bulb temperature, degrees C.
 * @param[in] rh_pct Relative humidity, percent.
 * @return Wet-bulb temperature, degrees C.
 */
double wet_bulb_temp_c(double temp_c, double rh_pct) {
    if (rh_pct < STULL_RH_MIN_PCT) rh_pct = STULL_RH_MIN_PCT;
    if (rh_pct > STULL_RH_MAX_PCT) rh_pct = STULL_RH_MAX_PCT;

    double wb_temp = temp_c * atan(STULL_C1 * sqrt(rh_pct + STULL_C2))
                   + atan(temp_c + rh_pct)
                   - atan(rh_pct - STULL_C3)
                   + STULL_C4 * rh_pct * sqrt(rh_pct) * atan(STULL_C5 * rh_pct)
                   - STULL_C6;

    return (wb_temp > temp_c) ? temp_c : wb_temp;
}

/**
 * @brief Ice-liquid ratio for a wet-bulb temperature.
 *
 * Cubic fit using ILR_COEFF_A to ILR_COEFF_D, clamped to 0.0-1.0. The ratio converts liquid-equivalent precipitation
 * rate into ice thickness on the probe.
 *
 * @param[in] wet_bulb_temp Wet-bulb temperature, degrees C.
 * @return The ratio, 0.0 to 1.0.
 */
double get_ilr(double wet_bulb_temp) {
    double ilr = ((ILR_COEFF_A * wet_bulb_temp + ILR_COEFF_B) * wet_bulb_temp + ILR_COEFF_C) * wet_bulb_temp + ILR_COEFF_D;
    
    // Clamp result to valid [0.0, 1.0] ratio bounds
    if (ilr < 0.0) return 0.0;
    if (ilr > 1.0) return 1.0;
    return ilr;
}

/**
 * @brief Random jitter for the probe frequency.
 *
 * @return A value in [-30.0, +30.0] Hz, uniformly distributed.
 * @note Not used by ice.c. Call srand() once at start-up before using it.
 */
float generate_jitter(void) {
    return ((float)rand() / (float)RAND_MAX) * 60.0f - 30.0f;
}
