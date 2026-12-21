/**
 * @file      skyvue8_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Implementation of the Campbell Scientific SkyVue8 helper functions.
 *
 * @par Modification history
 *           21/12/2026 - init_skyvue8_sensor() zeroes the struct (malloc left product_name, batch_num,
 *                        send_delay and smode uninitialised), uses gmtime_r(), checks ptr for NULL;
 *                        skyvue8_is_ready_to_send() compares fractional seconds (whole second maths could
 *                        report ready up to 1 s early) and is false when the interval is 0 (polled).
 *                        Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "crc_utils.h"
#include "skyvue8_utils.h"


/**
 * @brief Allocates a SkyVue8 sensor and sets its factory defaults.
 *
 * Defaults: serial number "SN1000", software version "004", address '0', POLL mode, 115200 8N1, polled
 * (measurement and message intervals 0). The date and time strings are set from the current UTC time.
 *
 * @param[out] ptr Receives the allocated sensor. Must be freed by the caller.
 * @return 0 on success, -1 if ptr is NULL or the memory could not be allocated.
 */
int init_skyvue8_sensor(skyvue8_sensor **ptr) {
    if (ptr == NULL) return -1;
    *ptr = calloc(1, sizeof(skyvue8_sensor)); // calloc, so every field not set below starts at zero.
    if (!*ptr) return -1;

    skyvue8_sensor *s = *ptr;
	// Identity
	strncpy(s->serial_number, "SN1000", MAX_SN_LEN - 1);
    s->serial_number[MAX_SN_LEN - 1] = '\0';
    strncpy(s->software_version, "004", MAX_SV_LEN - 1);
    s->software_version[MAX_SV_LEN - 1] = '\0';
    s->address = '0';
	// Configuration
    s->mode = SMODE_POLL;
	s->baud = 10; // 115200 default.
	s->data_f = 8;
	s->parity = 'N';
	s->stop_b = 1;
	s->initialized = true;
	s->measurement_period = 0; 		// 2-600, or 0 equals polled.
	s->message_interval = 0; 		// 2-600, or 0 equals polled.
	clock_gettime(CLOCK_MONOTONIC, &s->last_send_time);
	time_t now = time(NULL);
	struct tm utc;
	gmtime_r(&now, &utc);
	strftime(s->date_string, sizeof(s->date_string), "%Y/%m/%d", &utc);
	strftime(s->time_string, sizeof(s->time_string), "%H:%M:%S", &utc);
    return 0;
}

/**
 * @brief Checks whether the message interval has elapsed since the last transmission.
 *
 * Uses CLOCK_MONOTONIC, so system time changes have no effect.
 *
 * @param[in] sensor The sensor to check.
 * @return true if the sensor is in RUN mode, message_interval is not 0 and at least that many seconds have
 *         passed since last_send_time; false otherwise, or if sensor is NULL.
 * @note The caller must hold the lock that protects the sensor.
 */
bool skyvue8_is_ready_to_send(skyvue8_sensor *sensor) {
    if (!sensor || sensor->mode != SMODE_RUN || sensor->message_interval == 0) return false;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    double elapsed = (double)(now.tv_sec - sensor->last_send_time.tv_sec) +
                     (double)(now.tv_nsec - sensor->last_send_time.tv_nsec) / 1.0e9;

    return (elapsed >= (double)sensor->message_interval);
}
