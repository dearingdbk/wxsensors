/**
 * @file      console_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Thread-safe console output.
 */

#ifndef CONSOLE_UTILS_H
#define CONSOLE_UTILS_H

/**
 * @brief printf() to stdout under a mutex, then flush.
 * @param[in] fmt printf() style format string.
 * @param[in] ... Arguments for the format.
 */
void safe_console_print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/**
 * @brief fprintf() to stderr under a mutex, then flush.
 * @param[in] fmt printf() style format string.
 * @param[in] ... Arguments for the format.
 */
void safe_console_error(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** @brief Reserved for future use, does nothing (the mutex is static). */
void console_init(void);
/** @brief Destroys the console mutex. Call once, after every thread that prints has been joined. */
void console_cleanup(void);

#endif // CONSOLE_UTILS_H
