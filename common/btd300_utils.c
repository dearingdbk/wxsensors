/**
 * @file     btd300_utils.c
 * @author   Bruce Dearing
 * @date     21/12/2026
 * @version  1.1
 * @brief    Implementation of BTD-300-specific logic (sensor state, distance limits, date/time helpers).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "crc_utils.h"
#include "btd300_utils.h"


/**
 * @brief Allocates a BTD-300 sensor structure and sets every member to its default value.
 *
 * @param[out] ptr Receives the address of the allocated, zero-filled and initialised sensor.
 * @return 0 on success, -1 if memory allocation fails.
 *
 * Defaults: address 1, serial number "000008675309", RUN mode, 2 second interval, and the FAA flash limits
 * (5, 10, 20 and 30 NM, in decametres).
 *
 * @note Uses CLOCK_MONOTONIC for last_send_time. The caller must free the sensor.
 */
int init_BTD300_sensor(BTD300_sensor **ptr) {
    *ptr = calloc(1, sizeof(BTD300_sensor));
    if (!*ptr) return -1;

    BTD300_sensor *s = *ptr;
	// Identity
	strncpy(s->serial_number, "000008675309", MAX_SN_LEN - 1);
	s->serial_number[MAX_SN_LEN - 1] = '\0';

    s->address = 1;
	// Configuration
    s->mode = SMODE_RUN;
    s->message_interval = 2; // 0 means the sensor is polled.
    s->overhead = 926; // sets the overhead lightning limit to 5 NM or 926 decametres
    s->vicinity = 1852; // sets the overhead lightning limit to 10 NM or 1852 decametres
    s->near_distant = 3704; // sets the overhead lightning limit to 20 NM or 3704 decametres
    s->far_distant = 5556; // sets the overhead lightning limit to 30 NM or 5556 decametres
	clock_gettime(CLOCK_MONOTONIC, &s->last_send_time);
	s->initialized = true;
    return 0;
}

/**
 * @brief Determines if the message interval has elapsed since the last transmission.
 *
 * @param[in] sensor The sensor, with its mode and last_send_time.
 * @return true if the sensor is in RUN mode and the interval has passed, false otherwise (or if sensor is NULL).
 *
 * @note Uses CLOCK_MONOTONIC (whole seconds), so it is not affected by changes to the system clock.
 */
bool BTD300_is_ready_to_send(BTD300_sensor *sensor) {
    if (!sensor || sensor->mode != SMODE_RUN) return false;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    long seconds = now.tv_sec - sensor->last_send_time.tv_sec;
    if (seconds >= (long)sensor->message_interval) return true;

    return false;
}


/**
 * @brief Resets the flash distance limits to the FAA defaults (5, 10, 20, 30 NM).
 *
 * @param[in,out] ptr Pointer to the sensor pointer.
 * @return 0 on success, 1 if the sensor pointer is NULL.
 */
int reset_flash(BTD300_sensor **ptr) {
    if (*ptr == NULL) {
        perror("Unable to communicate with sensor");
        return 1;
    }
	BTD300_sensor *s = *ptr;
    s->overhead = 926; // sets the overhead lightning limit to 5 NM or 926 decametres
    s->vicinity = 1852; // sets the overhead lightning limit to 10 NM or 1852 decametres
    s->near_distant = 3704; // sets the overhead lightning limit to 20 NM or 3704 decametres
    s->far_distant = 5556; // sets the overhead lightning limit to 30 NM or 5556 decametres

    return 0;
}

/**
 * @brief Sets one of the flash distance limits.
 *
 * @param[in,out] ptr Pointer to the sensor pointer.
 * @param[in] distance_id 0 = overhead, 1 = vicinity, 2 = near distant, 3 = far distant. Any other value changes nothing.
 * @param[in] distance The new limit in decametres (stored as uint16_t).
 * @return 1 on success, -1 if the sensor pointer is NULL.
 */
int set_dist(BTD300_sensor **ptr, int distance_id, int distance) {
    if (*ptr == NULL) {
        perror("Unable to communicate with sensor");
        return -1;
    }

	switch(distance_id) {
		case 0:
    		(*ptr)->overhead = distance; // sets the overhead lightning limit to 'distance'
			break;
		case 1:
		    (*ptr)->vicinity = distance; // sets the overhead lightning limit to 'distance'
			break;
		case 2:
		    (*ptr)->near_distant = distance; // sets the overhead lightning limit to 'distance'
			break;
		case 3:
		    (*ptr)->far_distant = distance; // sets the overhead lightning limit to 'distance'
			break;
		default:
			// 99 or another bad number, do nothing.
			break;
	}

    return 1;
}


/**
 * @brief Converts a DDMMYY date string and an HHMMSS time string to a UTC epoch.
 *
 * @param[in] date_token The date string, e.g. "010124".
 * @param[in] time_token The time string, e.g. "235959".
 * @return The epoch (e.g. 2024-01-01 23:59:59 UTC), or 0 if either string is NULL or shorter than 6 characters.
 *
 * @note Uses UTC. The digits themselves are not validated.
 */
time_t parse_to_epoch(const char *date_token, const char *time_token)
{
    struct tm t = {0}; // Use a local tm struct, zeroized.

    if (date_token == NULL || time_token == NULL ||
        strnlen(date_token, 6) < 6 || strnlen(time_token, 6) < 6) return 0; // Too short to hold DDMMYY / HHMMSS.

    // Parse DDMMYY
    t.tm_mday  =  (date_token[0] - '0') * 10 + (date_token[1] - '0');
    t.tm_mon   = ((date_token[2] - '0') * 10 + (date_token[3] - '0')) - 1; // tm_mon is 0 indexed, subtract 1, to get the right month (03 == April).
    t.tm_year  =  (date_token[4] - '0') * 10 + (date_token[5] - '0') + 100; // years since 1900, add 100 to account for the century shift.

    // Parse HHMMSS
    t.tm_hour  = (time_token[0] - '0') * 10 + (time_token[1] - '0');
    t.tm_min   = (time_token[2] - '0') * 10 + (time_token[3] - '0');
    t.tm_sec   = (time_token[4] - '0') * 10 + (time_token[5] - '0');

    t.tm_isdst = 0; // We are using UTC, Daylight Savings Time is not in effect (Standard Time).

    return timegm(&t);
}


/**
 * @brief Formats an epoch as a DDMMYY string (UTC).
 *
 * @param[in] epoch The time to format.
 * @param[out] buf Receives the string, must hold at least DATE_STRING (7) bytes.
 */
void epoch_to_date(time_t epoch, char *buf)
{
    struct tm t;
	gmtime_r(&epoch, &t);
	strftime(buf, DATE_STRING, "%d%m%y", &t); // sizeof(buf) is the size of the pointer, not the buffer.
}

/**
 * @brief Formats an epoch as a HHMMSS string (UTC).
 *
 * @param[in] epoch The time to format.
 * @param[out] buf Receives the string, must hold at least TIME_STRING (7) bytes.
 */
void epoch_to_time(time_t epoch, char *buf)
{
    struct tm t;
	gmtime_r(&epoch, &t);
	strftime(buf, TIME_STRING, "%H%M%S", &t); // sizeof(buf) is the size of the pointer, not the buffer.
}
