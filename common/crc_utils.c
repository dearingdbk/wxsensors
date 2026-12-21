/**
 * @file      crc_utils.c
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Cyclic redundancy check (CRC) and checksum helpers for sensor emulation.
 *
 * @par Modification history
 *            21/12/2026 - crc_ccitt() result limited to 16 bits and bytes treated as unsigned, documentation corrected
 *                         (checksum_m256, calculate_cs2 and calculate_cs4 are sums, not XORs), Doxygen comments.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "crc_utils.h"

#define MAX_PACKET_LENGTH 256  ///< Longest buffer crc16() and checksum_m256() will process, longer ones return 0.

/**
 * @brief CRC-16/GENIBUS of a buffer: polynomial 0x1021, initial value 0xFFFF, final XOR 0xFFFF, no reflection.
 *
 * Check value for "123456789" is 0xD64E.
 *
 * @param[in] buffer The bytes to check.
 * @param[in] length Number of bytes, 1 to MAX_PACKET_LENGTH.
 * @return The CRC, or 0 if buffer is NULL or length is outside 1 to MAX_PACKET_LENGTH (a CRC of 0 is therefore not proof of success).
 */
unsigned short crc16(char *buffer, int length) {
	if (buffer == NULL || length <= 0 || length > MAX_PACKET_LENGTH) return 0;

    unsigned short crc = 0xFFFF;
    unsigned short m;
    int i, j;

    for (i=0; i < length; ++i) {
        crc ^= (unsigned char)buffer[i] << 8;
        for (j=0; j < 8; ++j) {
            m = (crc & 0x8000) ? 0x1021 : 0;
            crc <<= 1;
            crc ^= m;
        }
    }
    crc ^= 0xFFFF;
    return crc;
}

/**
 * @brief CRC-8 of a buffer: polynomial 0x07, initial value 0x00, final XOR 0xFF.
 *
 * Check value for "123456789" is 0x0B. Not used by any program at present.
 *
 * @param[in] data   The bytes to check.
 * @param[in] length Number of bytes.
 * @return The CRC.
 */
uint8_t calculate_crc8(const uint8_t *data, size_t length) {
    uint8_t crc = 0x00;
    const uint8_t poly = 0x07;

    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ poly;
            } else {
                crc <<= 1;
            } 
        }

    } 
    return crc ^ 0xFF;
}


/**
 * @brief CRC-16/XMODEM (polynomial 0x1021, initial value 0) of a NUL terminated string, using the byte-swap method.
 *
 * Check value for "123456789" is 0x31C3. Same result as crc16_ccitt(). Not used by any program at present.
 *
 * @param[in] line_of_data The string to check.
 * @return The 16-bit CRC, or 0 if the string is NULL.
 */
unsigned int crc_ccitt(char *line_of_data) {
	if (line_of_data == NULL) return 0;
    unsigned int crc; // Returned CRC value
    unsigned int i; // counter
    crc = 0x0000;
    size_t len = strlen(line_of_data);
	for (i=0; i < len; i++) {
        unsigned crc_new = (unsigned char)(crc >> 8) | (crc << 8);
        crc_new ^= (unsigned char)line_of_data[i];
        crc_new ^= (unsigned char)(crc_new & 0xff) >> 4;
        crc_new ^= crc_new << 12;
        crc_new ^= (crc_new & 0xff) << 5;
        crc = crc_new & 0xFFFFu; // Keep it to 16 bits, as the algorithm expects.
    }
    return (crc);
}


/**
 * @brief CRC-16/XMODEM of a buffer: polynomial 0x1021, initial value 0x0000, no reflection, no final XOR.
 *
 * Check value for "123456789" is 0x31C3.
 *
 * @param[in] data   The bytes to check.
 * @param[in] length Number of bytes.
 * @return The CRC.
 */
uint16_t crc16_ccitt(const uint8_t *data, size_t length) {
    uint16_t crc = 0x0000; // Initial value

    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;

        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}


/**
 * @brief 8-bit sum (modulo 256) of a buffer.
 *
 * To print in hex use, for example, safe_serial_write(fd, "%s%02X\r\n", str, checksum_m256(str, strlen(str))).
 *
 * @param[in] str_to_chk The bytes to sum, unsigned so there are no sign errors.
 * @param[in] length     Number of bytes, 1 to MAX_PACKET_LENGTH.
 * @return The sum modulo 256, or 0 if the buffer is NULL or length is outside 1 to MAX_PACKET_LENGTH.
 */
uint8_t checksum_m256(const uint8_t *str_to_chk, size_t length) {

    uint8_t checksum = 0;
    if (str_to_chk == NULL || length == 0 || length > MAX_PACKET_LENGTH) {
        return 0;
    }

	for (size_t i = 0; i < length; i++) {
		checksum += str_to_chk[i];
	}
    return (uint8_t)(checksum & 0xFF);
}

/**
 * @brief 8-bit XOR of every character of a string.
 *
 * @param[in] str_to_chk NUL terminated string.
 * @return The XOR, or 0 if the string is NULL.
 */
uint8_t checksumXOR(const char *str_to_chk) {

    uint8_t checksum = 0;
    if (str_to_chk == NULL) {
        return 0;
    }
    while (*str_to_chk != '\0') {
        checksum ^= (uint8_t)(*str_to_chk);
        str_to_chk++;
    }
    return checksum;
}


/**
 * @brief 8-bit sum (modulo 256) of a buffer, the CS2 checksum.
 *
 * @param[in] str Bytes to sum.
 * @param[in] len Number of bytes.
 * @return The sum modulo 256.
 */
unsigned char calculate_cs2(const char *str, size_t len) {
    unsigned char sum = 0;

    for (size_t i = 0; i < len; i++) {
        sum += (unsigned char)str[i];
    }

    return sum;
}

/**
 * @brief 16-bit sum (modulo 65536) of a buffer, the CS4 checksum.
 *
 * @param[in] str Bytes to sum.
 * @param[in] len Number of bytes.
 * @return The sum modulo 65536.
 */
uint16_t calculate_cs4(const char *str, size_t len) {
    uint16_t sum = 0; // uint16_t naturally wraps at 65535
    for (size_t i = 0; i < len; i++) {
        sum += (unsigned char)str[i];
    }
    return sum;
}


/**
 * @brief XOR checksum with the $ and * characters counted as 0, the CSX checksum.
 *
 * @param[in] str Bytes to check.
 * @param[in] len Number of bytes.
 * @return The XOR.
 */
unsigned char calculate_csx(const char *str, size_t len) {
    unsigned char xor_result = 0;

    for (size_t i = 0; i < len; i++) {
        unsigned char b = (unsigned char)str[i];

        // Apply the rule: b' = 0 if b = 36 ($) or 42 (*)
        if (b == 36 || b == 42) {
            b = 0;
        }

        xor_result ^= b;
    }
    return xor_result;
}

/**
 * @brief Single-character checksum of a string: (sum of the characters AND 0x3F) + 0x20.
 *
 * The result is always a printable character from space (0x20) to underscore (0x5F).
 *
 * @param[in] str NUL terminated string.
 * @return The checksum character, or a space if the string is NULL.
 */
char checksum(const char *str) {
    int sum = 0;

    if (str == NULL) return ' ';

    while (*str != '\0') {
        sum += (unsigned char)(*str);
        str++;
    }   
    return (char)((sum & 0x003F) + 0x0020);
}

