/**
 * @file      serial_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Serial port set-up, mode and baud rate selection, and thread-safe serial writes.
 *
 * @par Modification history
 *            21/12/2026 - is_valid_tty() reads the regex error before freeing the regex, safe_serial_write() keeps errno
 *                         across the unlock, SDI-12 no longer reports "RS-422 / RS-232 mode selected", a baud rate that
 *                         is not a standard value now warns, duplicate include removed, documentation corrected,
 *                         Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <linux/serial.h>
#include <regex.h>
#include <signal.h>
#include <stdatomic.h>
#include <time.h>
#include "serial_utils.h"

#define SERIAL_PORT "/dev/ttyUSB0"   ///< Default serial port (unused here, the programs have their own).
#define BAUD_RATE   B9600            ///< Default baud rate, used when an argument is invalid.
#define MAX_LINE_LENGTH 1024         ///< Unused.
#define MAX_MSG_BUF 256              ///< Size of the regerror() message buffer.
static pthread_mutex_t serial_write_mutex = PTHREAD_MUTEX_INITIALIZER; ///< Serialises every serial write.


/**
 * @brief printf() to a serial device under a mutex, so writes from different threads do not interleave.
 *
 * Uses vdprintf(), then waits for the output to be transmitted with tcdrain(). A failed write is reported on stderr.
 *
 * @param[in] fd  The open serial device.
 * @param[in] fmt printf() style format string.
 * @param[in] ... Arguments for the format.
 */
void safe_serial_write(int fd, const char *fmt, ...) {
    va_list args;
    pthread_mutex_lock(&serial_write_mutex);
    va_start(args, fmt);
    int result = vdprintf(fd, fmt, args);
    int saved_errno = errno; // Keep the write error safe from the calls below.
    va_end(args);

	if (result >= 0) {
        tcdrain(fd);  // Wait for output to be transmitted
    }

    pthread_mutex_unlock(&serial_write_mutex);

    if (result < 0) {
        fprintf(stderr, "Serial write error: %s\n", strerror(saved_errno));
    }
}

/**
 * @brief Destroys the serial write mutex.
 *
 * @note Call once, after every thread that writes has been joined.
 */
void serial_utils_cleanup(void) {
    pthread_mutex_destroy(&serial_write_mutex);
}

/**
 * @brief Converts a baud rate argument to a termios speed constant.
 *
 * @param[in] baud_rate The rate as text, e.g. "9600".
 * @return The matching speed_t (50 to 921600). B9600 with a warning on stderr if the text is not a positive number or is not
 *         a standard rate.
 */
speed_t get_baud_rate(const char *baud_rate) {
    char *endptr;
    long baud = strtol(baud_rate, &endptr, 10);

	// Check for conversion errors
    if (*endptr != '\0' || baud <= 0) {
        fprintf(stderr, "Warning: Invalid baud rate '%s', using default 9600\n", baud_rate);
        return BAUD_RATE;
    }

    switch (baud) {
        case 50: return B50;
        case 75: return B75;
        case 110: return B110;
        case 150: return B150;
        case 200: return B200;
        case 300: return B300;
        case 600: return B600;
        case 1200: return B1200;
        case 1800: return B1800;
        case 2400: return B2400;
        case 4800: return B4800;
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default:
            fprintf(stderr, "Warning: Unsupported baud rate '%s', using default 9600\n", baud_rate);
            return BAUD_RATE; // Default value
    }
}


/**
 * @brief Checks that a serial port name matches ^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$.
 *
 * Accepts /dev/ttyS0, /dev/ttyUSB0, /dev/ttyACM0, /dev/ttyV0 and /dev/ttyv0 style names.
 *
 * @param[in] str The port name.
 * @retval 0 The name matches.
 * @retval 1 No match, or the regular expression failed (reported on stderr).
 *
 * @note The "pts/" alternative only matches names such as /dev/ttypts/0, not the real /dev/pts/0.
 */
int is_valid_tty(const char *str) {
    regex_t regex;
    int reti;
    const char *pattern = "^/dev/tty(S|USB|ACM|V|v|pts/)[0-9]+$";

    // Compile the regular expression
    reti = regcomp(&regex, pattern, REG_EXTENDED);
    if (reti) {
        fprintf(stderr, "Could not compile regex\n");
        return 1; // Return 1 for error/no match
    }

    // Execute the regular expression
    reti = regexec(&regex, str, 0, NULL, 0);

    if (reti == 0) {
        regfree(&regex); // Free memory allocated to the pattern buffer by regcomp
        // Match found
        return 0;
    } else if (reti == REG_NOMATCH) {
        regfree(&regex);
        // No match
        return 1;
    } else {
        // Error. regerror() needs the regex, so read the message before freeing it.
        char msgbuf[MAX_MSG_BUF]; // 256
        regerror(reti, &regex, msgbuf, sizeof(msgbuf));
		msgbuf[sizeof(msgbuf) - 1] = '\0';  // Manually terminate for safety.
        regfree(&regex);
        fprintf(stderr, "Regex match failed: %s\n", msgbuf);
        return 1;
    }
}

// ---------------- Serial configuration ----------------


/**
 * @brief Converts a serial mode argument to a SerialMode.
 *
 * @param[in] mode "RS422", "RS485", "RS232" or "SDI12".
 * @return SERIAL_RS422 for RS422 and RS232 (electrically the same, full duplex with no RTS toggling), SERIAL_RS485,
 *         SERIAL_SDI12, or SERIAL_RS485 for anything else.
 */
SerialMode get_mode(const char *mode) {
    if (strcmp(mode, "RS422") == 0) {
        return SERIAL_RS422;
    } else if (strcmp(mode, "RS485") == 0) {
        return SERIAL_RS485;
    } else if (strcmp(mode, "RS232") == 0) {
		return SERIAL_RS422; // both RS422 and RS232 are electrically the same, both are full duplex and need no RTS toggling.
    } else if (strcmp(mode, "SDI12") == 0) {
		return SERIAL_SDI12;
    } else {
        return SERIAL_RS485;
    }
}


/**
 * @brief Wakes an SDI-12 sensor by sending a break and a short marking period, before sending a command.
 *
 * @param[in] fd The open serial device.
 * @note tcsendbreak() with 0 sends a break of 0.25 to 0.5 s on Linux, longer than the 12 ms SDI-12 asks for.
 */
void sdi12_wake_sensor(int fd) {
    // Send a break signal.
    tcsendbreak(fd, 0);
    // The SDI-12 standard requires at least 12ms of break
    // followed by an 8.3ms "marking" (idle) period.
    usleep(12000); // 12ms
    usleep(8300);  // 8.3ms
}


/**
 * @brief Opens and configures a serial port.
 *
 * Raw mode, no flow control, CLOCAL, and a read timeout of 0.1 s (VMIN 0, VTIME 1). RS232, RS422 and RS485 use 8N1 at
 * the given baud rate. SDI-12 is fixed at 1200 baud, 7E1. In RS485 mode the driver's RS-485 support is enabled with
 * RTS on send, if the driver allows it (otherwise a warning is printed and the port continues as RS-422).
 *
 * @param[in] portname  The device, e.g. /dev/ttyUSB0 (checked with is_valid_tty() by the caller).
 * @param[in] baud_rate A termios speed from get_baud_rate(), ignored for SDI-12.
 * @param[in] mode      The serial mode from get_mode().
 * @return The open file descriptor, or -1 on error (reported with perror()).
 */
int open_serial_port(const char* portname, speed_t baud_rate, SerialMode mode) {

    int fd = open(portname, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        perror("Error opening serial port");
        return -1;
    }

    struct termios tty;
    if (tcgetattr(fd, &tty) != 0) {
        perror("Error from tcgetattr");
        close(fd);
        return -1;
    }

    // Set raw mode
    cfmakeraw(&tty);

    // Set baud rate
	if (mode == SERIAL_SDI12) {
        // SDI-12 is STRICTLY 1200 baud
        cfsetospeed(&tty, B1200);
        cfsetispeed(&tty, B1200);

        // SDI-12 is 7 bits, Even parity, 1 stop bit (7E1)
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS7;      // 7 data bits
        tty.c_cflag |= PARENB;   // Enable parity
        tty.c_cflag &= ~PARODD;  // Even parity
        tty.c_cflag &= ~CSTOPB;  // 1 stop bit
    } else {
        // Standard RS-485 / RS-422 logic (8N1)
        cfsetospeed(&tty, baud_rate);
        cfsetispeed(&tty, baud_rate);

	    // 8N1
        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_cflag &= ~(PARENB | PARODD);
        tty.c_cflag &= ~CSTOPB;
    }

    tty.c_cflag |= CLOCAL | CREAD; // ignore modem lines

    // No RTS/CTS hardware flow control
    tty.c_cflag &= ~CRTSCTS;

	// No software control
	tty.c_iflag &= ~(IXON | IXOFF | IXANY); // Shut off software flow control

	// Start by clearing these for ALL modes to ensure raw input
	tty.c_iflag &= ~(BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

	if (mode == SERIAL_SDI12) {
    	// For SDI-12, do NOT ignore breaks
    	// the driver must respect the timing of the bus.
    	tty.c_iflag &= ~IGNBRK;
		tty.c_iflag |= BRKINT;   // Turn the break into an interrupt/event
		tty.c_iflag |= PARMRK;   // Mark parity errors and breaks in the input stream
	} else {
    	// For RS-485/422, ignoring breaks is safer
    	tty.c_iflag |= IGNBRK;
	}

    // Non-blocking read with timeout
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1;

	if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("Error from tcsetattr");
        close(fd);
        return -1;
    }

#ifdef TIOCSRS485
    if (mode == SERIAL_RS485) {
        struct serial_rs485 rs485conf;
        memset(&rs485conf, 0, sizeof(rs485conf));

        rs485conf.flags |= SER_RS485_ENABLED;         // Enable RS-485
        rs485conf.flags |= SER_RS485_RTS_ON_SEND;     // Drive RTS high while sending
        rs485conf.flags |= SER_RS485_RTS_AFTER_SEND;  // Lower RTS after sending
        rs485conf.delay_rts_before_send = 0;
        rs485conf.delay_rts_after_send  = 0;

        if (ioctl(fd, TIOCSRS485, &rs485conf) < 0) {
            perror("Warning: RS-485 mode not enabled (driver may not support)");
            printf("Continuing in RS-422/RS-232 mode.\n");
        } else {
            printf("RS-485 half-duplex mode enabled via ioctl.\n");
        }
    } else if (mode != SERIAL_SDI12) {
        printf("RS-422 / RS-232 mode selected.\n");
    }
#else
    printf("RS-485 ioctl not supported — using RS-422 mode.\n");
#endif
	const char* mode_str;
	if (mode == SERIAL_SDI12) mode_str = "SDI-12";
	else if (mode == SERIAL_RS485) mode_str = "RS-485";
	else mode_str = "RS-422/RS-232";

	printf("Opened %s (%s, %s)\n",
        				portname,
        				mode_str,
        				(mode == SERIAL_SDI12) ? "7E1 @ 1200 baud" : "8N1");
    // printf("Opened %s (%s, 8N1 @ baud)\n", portname, (mode == SERIAL_RS485) ? "RS-485" : "RS-422");
    return fd;
}
