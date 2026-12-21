/**
 * @file      dsp8100_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Helper functions for the Druck DPS8100 barometric pressure sensor emulator.
 *
 * Sensor initialisation, pressure unit names and the auto-send timing check.
 *
 * @par Modification history
 *           21/12/2026 - NULL checks in init_dsp8100_sensor() and update_message(), update_message()
 *                        now uses the whole 16 character message field (it truncated to 15), the
 *                        return values are documented, Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <regex.h>
#include <time.h>
#include <ctype.h>
#include "dsp8100_utils.h"



#define MAX_TOKENS 32 ///< Unused.
#define DT_STRING 7   ///< Unused.
char units_of_measure[25][50]; ///< Global array to hold the units of measurement available.
double coefficients[58];       ///< Global array to hold K coefficients of float values.


/**
 * @brief Fills the global coefficients array with the default K coefficients.
 *
 * @post coefficients[0..57] are set.
 */
void init_coefficients(void) {
    coefficients[0] = 9.173625E+02; coefficients[1] = -8.654275E-02; coefficients[2] = 3.705644E-05;
    coefficients[3] = 9.173625E+02; coefficients[4] = 9.173625E+02; coefficients[5] = 9.173625E+02;
    coefficients[6] = 9.173625E+02; coefficients[7] = 9.173625E+02; coefficients[8] = 9.173625E+02;
    coefficients[9] = 9.173625E+02; coefficients[10] = 9.173625E+02; coefficients[11] = 9.173625E+02;
    coefficients[12] = 9.173625E+02; coefficients[13] = 9.173625E+02; coefficients[14] = 9.173625E+02;
    coefficients[15] = 9.173625E+02; coefficients[16] = 9.173625E+02; coefficients[17] = 9.173625E+02;
    coefficients[18] = 9.173625E+02; coefficients[19] = 9.173625E+02; coefficients[20] = 9.173625E+02;
    coefficients[21] = 9.173625E+02; coefficients[22] = 9.173625E+02; coefficients[23] = 9.173625E+02;
    coefficients[24] = 9.173625E+02; coefficients[25] = 9.173625E+02; coefficients[26] = 9.173625E+02;
    coefficients[27] = 9.173625E+02; coefficients[28] = 9.173625E+02; coefficients[29] = 9.173625E+02;
    coefficients[30] = 9.173625E+02; coefficients[31] = 9.173625E+02; coefficients[32] = 9.173625E+02;
    coefficients[33] = 9.173625E+02; coefficients[34] = 9.173625E+02; coefficients[35] = 9.173625E+02;
    coefficients[36] = 9.173625E+02; coefficients[37] = 9.173625E+02; coefficients[38] = 9.173625E+02;
    coefficients[39] = 9.173625E+02; coefficients[40] = 9.173625E+02; coefficients[41] = 9.173625E+02;
    coefficients[42] = 9.173625E+02; coefficients[43] = 9.173625E+02; coefficients[44] = 9.173625E+02;
    coefficients[45] = 9.173625E+02; coefficients[46] = 9.173625E+02; coefficients[47] = 9.173625E+02;
    coefficients[48] = 9.173625E+02; coefficients[49] = 9.173625E+02; coefficients[50] = 9.173625E+02;
    coefficients[51] = 9.173625E+02; coefficients[52] = 9.173625E+02; coefficients[53] = 9.173625E+02;
    coefficients[54] = 9.173625E+02; coefficients[55] = 9.173625E+02; coefficients[56] = 9.173625E+02;
    coefficients[57] = 9.173625E+02;
}



/**
 * @brief Allocates a DPS8100 sensor and sets its default values.
 *
 * All fields not given a default start at zero (calloc). Defaults: serial number "1234567", model "DPS8100",
 * units hPa (code 4), direct mode (address 0), auto-send off, 9600 8N1.
 *
 * @param[out] ptr Receives the allocated sensor. Must be freed by the caller.
 * @return 0 on success, -1 if ptr is NULL or the memory could not be allocated.
 */
int init_dsp8100_sensor(dsp8100_sensor **ptr) {
    if (ptr == NULL) return -1;
    *ptr = calloc(1, sizeof(dsp8100_sensor)); // calloc, so every field not set below starts at zero.
    if (*ptr == NULL) {
        perror("Failed to allocate dsp8100_sensor");
        return -1;
    }
    snprintf((*ptr)->serial_number, MAX_SERIAL_STR, "%s", "1234567"); // placeholder serial number.
    snprintf((*ptr)->model_number, MAX_MODEL_NUM - 1, "%s", "DPS8100"); // sets the default model number.
    snprintf((*ptr)->user_message, MAX_MSG_STR - 1, "%s", ""); // sets the default user message to empty string '\0'.
    (*ptr)->min_pressure = 0.0f;
    (*ptr)->max_pressure = 1100.0f;
	(*ptr)->pressure_units = 4;  // 0-24, see unit codes, default is hPa.
	(*ptr)->sensor_type = 0;  // 0 gauge 1 absolute.
	(*ptr)->device_address = 0; // This is direct mode, our main, will re-address these sensors.
    (*ptr)->filter_number = 0; // sets the defualt filter factor to 0.
	(*ptr)->filter_prescaler = 0; // sets the defualt filter pre-scaler to 0.
	(*ptr)->transmission_interval = 0.0f; // auto-send off.
    (*ptr)->output_format = 1; // sets the defualt format to 1 R.
    (*ptr)->baud_rate = 9600; // Default to 9600
    (*ptr)->parity = 'N'; // I = Ignore, N = None, O = Odd, E = Even
    (*ptr)->data_bits = 8; // Default to 8
    (*ptr)->stop_bits = 1; // 1 or 2.
	(*ptr)->wait_interval = 22; // Number of chars trasmitted at 9600 baud for each sensor to wait.
	(*ptr)->term_chars = 1; // 1 or 2.
    (*ptr)->user_gain = 1.0f; // default 1.0f.
    (*ptr)->user_offset = 0.0f; // default 0.0f
    (*ptr)->slope = 0.0f; // ??
    (*ptr)->set_point = 0.0f; //
    (*ptr)->pin = 0; //
    (*ptr)->pin_set = false; //


    // Initialize the timer
    clock_gettime(CLOCK_MONOTONIC, &((*ptr)->last_send_time));

    return 0;
}

/**
 * @brief Returns the name of a pressure unit.
 *
 * @param[in] code Unit code 0-24.
 * @return The unit name, or "mbar" if the code is out of range.
 */
const char* get_pressure_units_text(uint8_t code) {
    static const char *units[] = {
        "mbar", "Pa", "kPa", "MPa", "hPa", "bar",
        "kg/cm2", "kg/m2", "mmHg", "cmHg", "mHg",
        "mmH2O", "cmH2O", "mH2O", "torr", "atm",
        "psi", "lb/ft2", "inHg", "inH2O4C", "ftH2O4C",
        "mbar", "inH2O20C", "ftH2O20C", "mbar"
    };
    if (code < 25) return units[code];
    return "mbar";
}

/**
 * @brief Sets the sensor's user message.
 *
 * The message is truncated to 16 characters.
 *
 * @param[in,out] ptr Pointer to the sensor pointer.
 * @param[in]     msg The new message, NUL terminated.
 * @return 1 on success, -1 if any argument is NULL.
 * @note Not used by dsp8100.c yet, the M command is not implemented.
 */
int update_message(dsp8100_sensor **ptr, char *msg) {
    if (ptr == NULL || *ptr == NULL || msg == NULL) return -1;
    snprintf((*ptr)->user_message, MAX_MSG_STR, "%s", msg); // sets the user message to msg.

    return 1;

}

/**
 * @brief Sets the sensor's pressure unit.
 *
 * @param[in,out] ptr     Pointer to the sensor pointer.
 * @param[in]     unit_id Unit code 0-24.
 * @return 1 on success, -1 if unit_id is out of range.
 * @note Not used by dsp8100.c, which sets the unit directly under its own lock.
 */
int update_units(dsp8100_sensor **ptr, uint8_t unit_id) {
    if (ptr != NULL && *ptr != NULL && unit_id < 25) {
        (*ptr)->pressure_units = unit_id; // sets default unit of measurement to unit ID.
        return 1;
    }
    return -1;
}


/**
 * @brief Checks whether the auto-send interval has elapsed since the last transmission.
 *
 * Uses CLOCK_MONOTONIC, so system time changes (DST, NTP) have no effect.
 *
 * @param[in] s The sensor to check.
 * @return true if auto-send is on and at least transmission_interval seconds have passed since last_send_time;
 *         false otherwise, or if s is NULL.
 * @note The caller must hold the lock that protects the sensor.
 */
bool dsp8100_is_ready_to_send(dsp8100_sensor *s) {
    if (s == NULL || s->transmission_interval <= 0.0f) return false;

    struct timespec now;
    // CLOCK_MONOTONIC is immune to system time changes (DST, NTP updates)
    clock_gettime(CLOCK_MONOTONIC, &now);

    // Calculate the difference in seconds
    double elapsed = (double)(now.tv_sec - s->last_send_time.tv_sec) +
                     (double)(now.tv_nsec - s->last_send_time.tv_nsec) / 1.0e9;

    return (elapsed >= (double)s->transmission_interval);
}
