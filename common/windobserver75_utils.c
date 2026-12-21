/**
 * @file      windobserver75_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Implementation of Gill Wind Observer 75 specific logic.
 *
 * @par Modification history
 *            21/12/2026 - init uses calloc and checks its argument, WO75_is_ready_to_send() includes the continuous
 *                         averaged mode (M15), file name and comments corrected, Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "crc_utils.h"
#include "windobserver75_utils.h"


/**
 * @brief Allocates a sensor and sets it to its default values.
 *
 * Defaults: address A, mode M2 (continuous ASCII polar), units M (metres per second) and 4 Hz output. The sensor clock
 * starts at the current UTC time of day.
 *
 * @param[out] ptr Receives the new sensor. Must be freed by the caller.
 * @retval 0  Success.
 * @retval -1 ptr is NULL or the allocation failed.
 */
int init_WO75_sensor(WO75_sensor **ptr) {
    if (ptr == NULL) return -1;
    *ptr = calloc(1, sizeof(WO75_sensor));
    if (!*ptr) return -1;
    WO75_sensor *s = *ptr;
	// Identity
    s->address = 'A';
	// Configuration
    s->mode = SMODE_M2;
	s->units = NUM_TO_UNITS[1]; // U1-U5 default is U1 metres per second.
    s->output_rate = HZ_TO_NANOSECONDS[4]; // 1-10 Hz 4 is the default 0.25 seconds.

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
 * @brief Tells whether the sensor is in a continuous mode, so the sender thread should send a message.
 *
 * This sensor works on sub-second timing, so the timing is done by the sender thread's wait and last_send_time is not
 * checked here.
 *
 * @param[in] sensor The sensor.
 * @return true for the continuous modes M1, M2, M5 and M15, false for the polled modes or a NULL sensor.
 */
bool WO75_is_ready_to_send(WO75_sensor *sensor) {
    if (!sensor) return false;
	// Because this specific Gill Windobserver 75 sensor operates on sub-second timing, we have removed the checks for last-send time on all continuous modes.
    if (sensor->mode == SMODE_M1) return true;
    if (sensor->mode == SMODE_M2) return true;
    if (sensor->mode == SMODE_M5) return true;
    if (sensor->mode == SMODE_M15) return true;
    return false;
}
