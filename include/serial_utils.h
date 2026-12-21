/**
 * @file      serial_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Serial port set-up and thread-safe serial writes.
 *
 * @par Modification history
 *            21/12/2026 - file name and purpose corrected, Doxygen comments.
 */

#ifndef SERIAL_UTILS_H
#define SERIAL_UTILS_H

#include <termios.h>

/// Serial line standard.
typedef enum {
    SERIAL_RS422,  ///< RS-422, also used for RS-232.
    SERIAL_RS485,  ///< RS-485 half duplex, with the driver's RS-485 mode enabled.
    SERIAL_SDI12   ///< SDI-12 protocol, assuming a USB adaptor (1200 baud, 7E1).
} SerialMode;

/** @brief Convert a baud rate argument to a speed_t. */
speed_t get_baud_rate(const char *baud_rate);
/** @brief Check a serial port name against ^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$, 0 if it matches. */
int is_valid_tty(const char *str) __attribute__((nonnull(1)));
/** @brief Convert a mode argument to a SerialMode. */
SerialMode get_mode(const char *mode) __attribute__((nonnull(1)));
/** @brief Open and configure a serial port, -1 on error. */
int open_serial_port(const char* portname, speed_t baud_rate, SerialMode mode)__attribute__((nonnull(1))) __attribute__((warn_unused_result));
/**
 * @brief printf() to a serial device under a mutex.
 * @param[in] fd  The open serial device.
 * @param[in] fmt printf() style format string.
 * @param[in] ... Arguments for the format.
 */
void safe_serial_write(int fd, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
/** @brief Destroy the serial write mutex. */
void serial_utils_cleanup(void);
/** @brief Send a break to wake an SDI-12 sensor. */
void sdi12_wake_sensor(int fd);

#endif
