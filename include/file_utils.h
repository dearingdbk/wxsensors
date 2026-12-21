/**
 * @file      file_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Thread-safe file reading utilities for sensor data files.
 */

#ifndef FILE_UTILS_H
#define FILE_UTILS_H

#include <stdio.h>
#include <pthread.h>

/** @brief Next line of a file as a heap copy (caller frees), rewinding at EOF. NULL on error or an empty file. */
char *get_next_line_copy(FILE *file_ptr, pthread_mutex_t *file_mutex);

/** @brief Reserved for future use, does nothing. */
void file_utils_cleanup(void);

#endif // FILE_UTILS_H
