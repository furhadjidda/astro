/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef IIM42652_CONVERSION_H
#define IIM42652_CONVERSION_H

#include <stdint.h>

static inline float iim42652_accel_raw_to_ms2(int16_t raw, unsigned int range) {
    return ((float)raw / (2048.0f * (float)(1U << range))) * 9.80665f;
}

static inline float iim42652_gyro_raw_to_rad_s(int16_t raw, unsigned int range) {
    static const float lsb_per_dps[] = {16.4f, 32.8f, 65.5f, 131.0f, 262.0f, 524.3f, 1048.6f, 2097.2f};
    return ((float)raw / lsb_per_dps[range]) * (3.14159265358979323846f / 180.0f);
}

#endif
