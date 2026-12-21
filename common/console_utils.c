/**
 * @file      console_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Thread-safe console output, so messages from different threads do not interleave.
 */

#include <stdio.h>
#include <stdarg.h>
#include <pthread.h>
#include "console_utils.h"

static pthread_mutex_t console_mutex = PTHREAD_MUTEX_INITIALIZER; ///< Serialises every console write.

/**
 * @brief Prints a formatted message to stdout and flushes it.
 *
 * @param[in] fmt printf() style format string.
 * @param[in] ... Arguments for the format.
 */
void safe_console_print(const char *fmt, ...) {
    va_list args;
    pthread_mutex_lock(&console_mutex);
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
    fflush(stdout);
    pthread_mutex_unlock(&console_mutex);
}

/**
 * @brief Prints a formatted message to stderr and flushes it.
 *
 * @param[in] fmt printf() style format string.
 * @param[in] ... Arguments for the format.
 */
void safe_console_error(const char *fmt, ...) {
    va_list args;
    pthread_mutex_lock(&console_mutex);
    va_start(args, fmt);
    vfprintf(stderr, fmt, args);
    va_end(args);
    fflush(stderr);
    pthread_mutex_unlock(&console_mutex);
}

/**
 * @brief Reserved for future use, does nothing.
 */
void console_init(void) {
    // Currently nothing needed, but useful for future extensions
}

/**
 * @brief Destroys the console mutex.
 *
 * @note Call once, after every thread that prints has been joined. safe_console_print() and
 *       safe_console_error() must not be called afterwards.
 */
void console_cleanup(void) {
    pthread_mutex_destroy(&console_mutex);
}
