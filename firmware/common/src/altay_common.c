#include "altay/altay_types.h"

float altay_wrap_pi_f(float rad) {
    if (!altay_isfinite_f(rad)) {
        return 0.0f;
    }
    while (rad > ALTAY_PI_F) {
        rad -= ALTAY_TWO_PI_F;
    }
    while (rad < -ALTAY_PI_F) {
        rad += ALTAY_TWO_PI_F;
    }
    return rad;
}

float altay_wrap_2pi_f(float rad) {
    if (!altay_isfinite_f(rad)) {
        return 0.0f;
    }
    while (rad >= ALTAY_TWO_PI_F) {
        rad -= ALTAY_TWO_PI_F;
    }
    while (rad < 0.0f) {
        rad += ALTAY_TWO_PI_F;
    }
    return rad;
}

uint16_t altay_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    if (data == NULL) {
        return 0u;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8u);
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((uint16_t)(crc << 1u) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1u);
            }
        }
    }
    return crc;
}

uint8_t altay_odd_parity16(uint16_t word) {
    uint16_t v = word;
    v ^= (uint16_t)(v >> 8u);
    v ^= (uint16_t)(v >> 4u);
    v ^= (uint16_t)(v >> 2u);
    v ^= (uint16_t)(v >> 1u);
    return (uint8_t)((~v) & 1u);
}
