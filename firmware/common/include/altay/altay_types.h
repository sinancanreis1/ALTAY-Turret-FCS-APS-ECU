/**
 * @file altay_types.h
 * @brief Common zero-heap deterministic types, units, and safety helpers for
 *        ALTAY Main Battle Tank Turret Mission ECU (VOLKAN-II FCS + AKKOR APS).
 *
 * Coding discipline: ISO C11, zero dynamic memory allocation, MISRA-C:2012
 * aligned fixed-width types and explicit status codes.
 */

#ifndef ALTAY_TYPES_H
#define ALTAY_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ALTAY_PI_F          3.14159265358979323846f
#define ALTAY_TWO_PI_F      6.28318530717958647692f
#define ALTAY_DEG_TO_RAD_F  (ALTAY_PI_F / 180.0f)
#define ALTAY_RAD_TO_DEG_F  (180.0f / ALTAY_PI_F)
#define ALTAY_RAD_TO_MRAD_F 1000.0f
#define ALTAY_MRAD_TO_RAD_F 0.001f

typedef enum {
    ALTAY_OK = 0,
    ALTAY_ERR_NULL_PTR = -1,
    ALTAY_ERR_INVALID_ARG = -2,
    ALTAY_ERR_FULL = -3,
    ALTAY_ERR_EMPTY = -4,
    ALTAY_ERR_TIMEOUT = -5,
    ALTAY_ERR_SAFETY_INHIBIT = -6,
    ALTAY_ERR_BUS_FAULT = -7,
    ALTAY_ERR_PARITY = -8,
    ALTAY_ERR_LOCKSTEP_MISMATCH = -9,
    ALTAY_ERR_OVERRUN = -10
} altay_status_t;

typedef struct {
    float x;
    float y;
    float z;
} altay_vec3_t;

/* Inline deterministic math helpers */
static inline float altay_clamp_f(float val, float lo, float hi) {
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static inline float altay_abs_f(float val) {
    return (val < 0.0f) ? -val : val;
}

static inline bool altay_isfinite_f(float val) {
    /* IEEE-754 finite check without relying on -ffast-math quirks */
    return (val == val) && (val > -1.0e30f) && (val < 1.0e30f);
}

/**
 * @brief Wrap angle in radians to [-pi, +pi].
 */
float altay_wrap_pi_f(float rad);

/**
 * @brief Wrap azimuth angle in radians to [0, 2*pi).
 */
float altay_wrap_2pi_f(float rad);

/**
 * @brief Compute CRC-16/CCITT-FALSE over a byte buffer.
 */
uint16_t altay_crc16_ccitt(const uint8_t *data, size_t len);

/**
 * @brief Compute odd parity bit (1 if popcount of lower 16 bits is even).
 */
uint8_t altay_odd_parity16(uint16_t word);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_TYPES_H */
