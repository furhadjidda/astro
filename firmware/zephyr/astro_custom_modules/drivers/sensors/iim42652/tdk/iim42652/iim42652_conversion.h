/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef IIM42652_CONVERSION_H
#define IIM42652_CONVERSION_H

#include <stdint.h>

static inline float iim42652_gyro_raw_to_rad_s(int16_t raw, float lsb_per_dps) {
    return ((float)raw / lsb_per_dps) * (3.14159265358979323846f / 180.0f);
}

#endif
