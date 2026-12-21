/**
 * @file      crc_utils.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     CRC and checksum helpers for sensor emulation.
 *
 * @par Modification history
 *            21/12/2026 - added stddef.h (size_t), header text corrected, Doxygen comments.
 */

#ifndef CRC_UTILS_H
#define CRC_UTILS_H

#include <stddef.h>
#include <stdint.h>

/** @brief CRC-16/GENIBUS of a buffer (0 if NULL or longer than 256 bytes). */
unsigned short crc16(char *buffer, int length);
/** @brief CRC-16/XMODEM of a string, byte-swap method. */
unsigned int crc_ccitt(char *line_of_data);
/** @brief CRC-16/XMODEM of a buffer. */
uint16_t crc16_ccitt(const uint8_t *data, size_t length);
/** @brief 8-bit sum (modulo 256) of a buffer (0 if NULL or longer than 256 bytes). */
uint8_t checksum_m256(const uint8_t *str_to_chk, size_t length);
/** @brief 8-bit XOR of a string. */
uint8_t checksumXOR(const char *str_to_chk);
/** @brief 8-bit sum of a buffer (CS2). */
unsigned char calculate_cs2(const char *str, size_t len);
/** @brief 16-bit sum of a buffer (CS4). */
uint16_t calculate_cs4(const char *str, size_t len);
/** @brief XOR checksum ignoring $ and * (CSX). */
unsigned char calculate_csx(const char *str, size_t len);
/** @brief Single printable checksum character of a string. */
char checksum(const char *str);
/** @brief CRC-8 (polynomial 0x07, final XOR 0xFF) of a buffer. */
uint8_t calculate_crc8(const uint8_t *data, size_t length);

#endif
