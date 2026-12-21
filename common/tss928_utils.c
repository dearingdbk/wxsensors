/**
 * @file      tss928_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Implementation of the Vaisala TSS928 lightning sensor state and strike bin logic.
 *
 * @par Modification history
 *            21/12/2026 - Strike counts widened to 16 bits (255 and above wrapped), rotation angle widened to 16 bits,
 *                         restore_sensor() recounts the totals, init uses calloc and checks its argument,
 *                         TSS928_is_ready_to_send() uses fractional seconds and is false for an interval of 0, Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "crc_utils.h"
#include "tss928_utils.h"


/**
 * @brief Allocates a sensor and sets it to its default values.
 *
 * Defaults: address 1, polled mode (interval 0), rotation angle 120, ageing interval 15 minutes, empty strike bins,
 * identity strings for a TSS928 V2.0. The sensor clock starts at the current UTC time of day.
 *
 * @param[out] ptr Receives the new sensor. Must be freed by the caller.
 * @retval 0  Success.
 * @retval -1 ptr is NULL or the allocation failed.
 */
int init_TSS928_sensor(TSS928_sensor **ptr) {
    if (ptr == NULL) return -1;
    *ptr = calloc(1, sizeof(TSS928_sensor));
    if (!*ptr) return -1;
    TSS928_sensor *s = *ptr;
	memset(&s->strikes, 0, sizeof(s->strikes));
	// Identity
	strncpy(s->serial_number, "000008675309", MAX_SN_LEN - 1);
	s->serial_number[MAX_SN_LEN - 1] = '\0';
    strncpy(s->loader_version, "TSS928 Loader Version 1.5", MAX_UNIT_STR - 1);
    s->loader_version[MAX_UNIT_STR - 1] = '\0';
	strncpy(s->software_version, "TSS928 2.0 September 6, 2001", MAX_UNIT_STR - 1);
	s->software_version[MAX_UNIT_STR - 1] = '\0';
	strncpy(s->copyright_information, "Copyright (c) 2001, Global Atmospherics, Inc", MAX_UNIT_STR - 1);
	s->copyright_information[MAX_UNIT_STR - 1] = '\0';

    s->address = 1;
	// Configuration
    s->mode = SMODE_POLL;
    s->message_interval = 0; // 0 means the TSS928 is polled.
    s->overhead = 5; // sets the overhead lightning limit to 5 NM or 926 decametres
    s->near = 10; // sets the overhead lightning limit to 20 NM or 3704 decametres
    s->distant = 30; // sets the overhead lightning limit to 30 NM or 5556 decametres
	s->rotation_angle = 120;
	s->strikes.aging_interval = 15;
	s->strikes.current_minute_index = 0;
    s->strikes.total_strikes_since_reset = 0; // Stores the total strikes since the system has been running.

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
 * @brief Tells whether a periodic message is due.
 *
 * @param[in] sensor The sensor, last_send_time must come from CLOCK_MONOTONIC.
 * @return true if the sensor is in RUN mode, has a non-zero interval, and at least that many seconds (fractions counted)
 *         have passed since the last send. false otherwise, including for a NULL sensor.
 */
bool TSS928_is_ready_to_send(TSS928_sensor *sensor) {
    if (!sensor || sensor->mode != SMODE_RUN || sensor->message_interval == 0) return false;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    double elapsed = (double)(now.tv_sec - sensor->last_send_time.tv_sec) +
                     (double)(now.tv_nsec - sensor->last_send_time.tv_nsec) / 1.0e9;

    return (elapsed >= (double)sensor->message_interval);
}

/**
 * @brief Adds ground strikes to the current minute of a range ring and quadrant.
 *
 * @param[in,out] bin            The strike bins. Updates the history, the ring/quadrant total and the grand total.
 * @param[in]     ring_index     NEAR (0) or DIST (1).
 * @param[in]     quadrant_index NORTH (0) to NORTH_WEST (7).
 * @param[in]     strike_count   Strikes to add.
 *
 * @note The indexes are not range checked.
 */
void record_ground_strike(StrikeBin *bin, uint8_t ring_index, uint8_t quadrant_index, uint16_t strike_count){
	bin->ground_history[ring_index][quadrant_index][bin->current_minute_index]+= strike_count;
	bin->ground_totals[ring_index][quadrant_index]+= strike_count;
    bin->total_strikes_since_reset += strike_count;
}

/**
 * @brief Adds overhead strikes to the current minute.
 *
 * @param[in,out] bin          The strike bins.
 * @param[in]     strike_count Strikes to add.
 */
void record_overhead_strike(StrikeBin *bin, uint16_t strike_count){
	bin->overhead_history[bin->current_minute_index]+= strike_count;
	bin->overhead_total+= strike_count;
    bin->total_strikes_since_reset += strike_count;
}

/**
 * @brief Adds intra-cloud flashes to the current minute.
 *
 * @param[in,out] bin          The strike bins.
 * @param[in]     strike_count Flashes to add.
 */
void record_cloud_strike(StrikeBin *bin, uint16_t strike_count){
	bin->cloud_history[bin->current_minute_index] += strike_count;
	bin->cloud_total += strike_count;
    bin->total_strikes_since_reset += strike_count;
}


/**
 * @brief Moves the bins on by one minute and drops the minute that has aged out.
 *
 * The slot that becomes current is subtracted from every total and cleared, so the totals always cover the last
 * aging_interval minutes.
 *
 * @param[in,out] bin The strike bins.
 */
void advance_one_minute(StrikeBin *bin){
	bin->current_minute_index = (bin->current_minute_index + 1) % bin->aging_interval;
    uint8_t stale_index = bin->current_minute_index; // Set the stale index to the current minute index.

	for (int i = 0; i < RANGE_RINGS; i++) {
		for (int j = 0; j < QUADRANTS; j++) {
			bin->ground_totals[i][j] -= bin->ground_history[i][j][stale_index]; // loop through and subtract the stale bin from the totals
			bin->ground_history[i][j][stale_index] = 0; // zero out the stale bin.
		}
	}

	bin->overhead_total -= bin->overhead_history[stale_index];
	bin->overhead_history[stale_index] = 0;

	bin->cloud_total -= bin->cloud_history[stale_index];
	bin->cloud_history[stale_index] = 0;

    // bin->current_minute_index = (bin->current_minute_index + 1) % bin->aging_interval;
}


/**
 * @brief Runs the self test, which for the emulator just clears total_strikes_since_reset.
 *
 * @param[in,out] sensor The sensor.
 */
void conduct_self_test(TSS928_sensor *sensor) {
	sensor->strikes.total_strikes_since_reset = 0; // reset the total strikes.
}


/**
 * @brief Clears every strike bin, sets the ageing interval back to 15 minutes and restarts the run time.
 *
 * @param[in,out] sensor The sensor.
 */
void reset_sensor(TSS928_sensor *sensor) {
	memset(&sensor->strikes, 0, sizeof(sensor->strikes)); // zero out the strike struct
    sensor->strikes.aging_interval = 15;
	clock_gettime(CLOCK_MONOTONIC, &sensor->sensor_start_time); // Reset the runtime of the sensor.
}


/**
 * @brief Sets the sensor clock from an hh:mm:ss string.
 *
 * @param[in]  time_str    The new time, e.g. 12:30:00.
 * @param[out] sensor_time Receives tm_hour, tm_min and tm_sec.
 * @retval 0  Updated.
 * @retval -1 time_str is not three numbers separated by colons.
 * @retval -2 A field is out of range (hours 0-23, minutes and seconds 0-59).
 */
int update_sensor_time(const char *time_str, struct tm *sensor_time) {
    int h, m, s;

    if (sscanf(time_str, "%d:%d:%d", &h, &m, &s) != 3) {
        return -1; // Invalid format
    }

    if (h < 0 || h > 23 || m < 0 || m > 59 || s < 0 || s > 59) {
        return -2; // Out of range
    }

    sensor_time->tm_hour = h;
    sensor_time->tm_min = m;
    sensor_time->tm_sec = s;

    return 0;
}

/**
 * @brief Restores the defaults: angle 0 and a 15 minute ageing interval.
 *
 * The totals are recounted by set_aging_interval(), so none are left from a longer window.
 *
 * @param[in,out] sensor The sensor.
 */
void restore_sensor(TSS928_sensor *sensor) {
	sensor->rotation_angle = 0;
	set_aging_interval(&sensor->strikes, 15); // Recounts the totals for a 15 minute window, just setting aging_interval would leave anything older than 15 minutes counted forever.
}

/**
 * @brief Changes the ageing window and recounts the totals to match.
 *
 * Minutes at or beyond the new interval are cleared, the totals are rebuilt from what is left, and the current
 * minute index wraps to 0 if it is outside the new window.
 *
 * @param[in,out] bin          The strike bins. Left alone if NULL.
 * @param[in]     new_interval Minutes, 1 to MAX_HISTORY_MINS. Ignored if outside that range.
 */
void set_aging_interval(StrikeBin *bin, uint8_t new_interval) {
    if (!bin || new_interval == 0 || new_interval > MAX_HISTORY_MINS) return;

    for (uint8_t m = new_interval; m < MAX_HISTORY_MINS; m++) {
        for (int i = 0; i < RANGE_RINGS; i++) {
            for (int j = 0; j < QUADRANTS; j++){
                bin->ground_history[i][j][m] = 0;
            }    
       }
        bin->overhead_history[m] = 0;
        bin->cloud_history[m] = 0; 
    } 

    memset(bin->ground_totals, 0, sizeof(bin->ground_totals));
    bin->overhead_total = 0;
    bin->cloud_total = 0;

    for (uint8_t m = 0; m < new_interval; m++) {
        for (int i = 0; i < RANGE_RINGS; i++) {
            for (int j = 0; j < QUADRANTS; j++) {
                bin->ground_totals[i][j] += bin->ground_history[i][j][m];
            }
        }
        bin->overhead_total += bin->overhead_history[m];
        bin->cloud_total += bin->cloud_history[m];
    }

    bin->aging_interval = new_interval;
    if (bin->current_minute_index >= new_interval) {
        bin->current_minute_index = 0;
    }
}
