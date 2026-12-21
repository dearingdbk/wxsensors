/**
 * @file      file_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Thread-safe file reading utilities for sensor data files.
 *
 * Reads lines from a file under a mutex, rewinding to the start at the end of a regular file so the data repeats.
 *
 * @par Modification history
 *            21/12/2026 - time_t cast for printf, Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include "file_utils.h"

#define MAX_LINE_LENGTH 1024 ///< Size of the line buffer. A longer line is returned in pieces of at most 1023 characters.

/**
 * @brief Reads the next line of a file under a mutex, rewinding to the start at the end of a regular file.
 *
 * On EOF a regular file is rewound and the first line returned, so the data loops. A pipe or stream cannot be
 * rewound: its EOF flag is cleared and NULL is returned, so the caller can try again later.
 *
 * @param[in] file_ptr   An open file.
 * @param[in] file_mutex Mutex that serialises access to file_ptr, initialised by the caller.
 * @return A heap copy of the line without its CR/LF, which the caller must free(), or NULL if file_ptr is NULL,
 *         the file is empty or unreadable, a stream has run dry, or the allocation failed.
 *
 * @note Lines of 1024 characters or more are split: the rest comes back from the next call as another line.
 */
char *get_next_line_copy(FILE *file_ptr, pthread_mutex_t *file_mutex) {
    char temp[MAX_LINE_LENGTH];

    pthread_mutex_lock(file_mutex);
    // Validate input
    if (!file_ptr) {
        pthread_mutex_unlock(file_mutex);
        fprintf(stderr, "Error: NULL file pointer passed to get_next_line_copy\n");
        return NULL;
    }

    // Try to read a line
    if (!fgets(temp, sizeof(temp), file_ptr)) {
        // EOF or error encountered

        // Try to rewind the file (works for regular files, not pipes)
        if (fseek(file_ptr, 0, SEEK_SET) == 0) {
            // Successfully rewound - this is a regular file
            // Try reading again from the beginning
            if (!fgets(temp, sizeof(temp), file_ptr)) {
                // File is empty or error on second read
                pthread_mutex_unlock(file_mutex);
                fprintf(stderr, "Error: File is empty or unreadable\n");
                return NULL;
            }
            // Successfully read after rewind - fall through to return
        }
        else {
            // fseek failed - this is likely a pipe or non-seekable stream
            // Clear the EOF indicator so future reads can try again
            clearerr(file_ptr);
            pthread_mutex_unlock(file_mutex);

            // Log to help diagnose network/pipe issues
            fprintf(stderr, "[%ld] Stream EOF reached. Waiting for more data...\n", (long)time(NULL));
            return NULL;
        }
    }

    pthread_mutex_unlock(file_mutex);

    // Successfully read a line - now process it

    // Strip trailing CR/LF characters safely
    // strcspn finds the first occurrence of \r or \n and returns its position
    temp[strcspn(temp, "\r\n")] = '\0';

    // Create a heap-allocated copy to return
    char *result = strdup(temp);
    if (!result) {
        fprintf(stderr, "Error: Memory allocation failed in get_next_line_copy\n");
        return NULL;
    }

    return result;
}

/**
 * @brief Reserved for future use, does nothing.
 */
void file_utils_cleanup(void) {
    // Currently nothing to clean up.
}
