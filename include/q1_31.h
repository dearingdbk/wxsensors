/**
 * @file      q1_31.h
 * @author    Bruce Dearing
 * @date      21/12/2026
 * @version   1.1
 * @brief     Q1.31 fixed point arithmetic: a signed 32-bit value holding -1.0 up to just under 1.0 (1.0 - 2^-31).
 *
 * @par Modification history
 *            21/12/2026 - results now saturate instead of overflowing (signed overflow is undefined behaviour in C),
 *                         q1_from_double(1.0) no longer overflows, q1_div() checks for a zero divisor and no longer
 *                         left-shifts a negative number. Doxygen comments.
 */

#ifndef Q1_31_H
#define Q1_31_H

#include <stdint.h>

/// A Q1.31 fixed point number.
typedef int32_t q1_31;

#define Q1_SHIFT 31                   ///< Number of fraction bits.
#define Q1_SCALE (1LL << Q1_SHIFT)    ///< 2^31, the value of 1.0 before saturation.

/// @cond INTERNAL
static inline q1_31 q1_saturate(int64_t x) {
    if (x > INT32_MAX) return INT32_MAX;
    if (x < INT32_MIN) return INT32_MIN;
    return (q1_31)x;
}
/// @endcond

/**
 * @brief Converts a double to Q1.31.
 * @param[in] x The value. Anything at or above 1.0 gives the largest value, anything below -1.0 the smallest.
 * @return The Q1.31 value, truncated towards zero. 0 for NaN.
 */
static inline q1_31 q1_from_double(double x) {
    if (x != x) return 0;
    if (x >= 1.0) return INT32_MAX;
    if (x <= -1.0) return INT32_MIN;
    return (q1_31)(x * (double)Q1_SCALE);
}

/**
 * @brief Converts a Q1.31 value to a double.
 * @param[in] x The Q1.31 value.
 * @return The value, -1.0 up to just under 1.0.
 */
static inline double q1_to_double(q1_31 x) {
    return (double)x / (double)Q1_SCALE;
}

/**
 * @brief Adds two Q1.31 values, saturating at the limits.
 * @param[in] a First value.
 * @param[in] b Second value.
 * @return a + b.
 */
static inline q1_31 q1_add(q1_31 a, q1_31 b) {
    return q1_saturate((int64_t)a + (int64_t)b);
}

/**
 * @brief Subtracts two Q1.31 values, saturating at the limits.
 * @param[in] a First value.
 * @param[in] b Second value.
 * @return a - b.
 */
static inline q1_31 q1_sub(q1_31 a, q1_31 b) {
    return q1_saturate((int64_t)a - (int64_t)b);
}

/**
 * @brief Multiplies two Q1.31 values using a 64-bit intermediate, saturating at the limits.
 * @param[in] a First value.
 * @param[in] b Second value.
 * @return a * b. Only -1.0 * -1.0 saturates.
 */
static inline q1_31 q1_mul(q1_31 a, q1_31 b) {
    int64_t temp = (int64_t)a * (int64_t)b;
    return q1_saturate(temp >> Q1_SHIFT); // Arithmetic shift rounds towards minus infinity, as before.
}

/**
 * @brief Divides two Q1.31 values, saturating at the limits.
 * @param[in] a The dividend.
 * @param[in] b The divisor.
 * @return a / b. The largest or smallest value (by the sign of a) if b is 0, and 0 if both are 0.
 */
static inline q1_31 q1_div(q1_31 a, q1_31 b) {
    if (b == 0) return (a > 0) ? INT32_MAX : (a < 0) ? INT32_MIN : 0;
    int64_t temp = (int64_t)a * Q1_SCALE;
    return q1_saturate(temp / b);
}

#endif // Q1_31_H
