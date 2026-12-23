/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <math.h>

#include "../astro_custom_modules/drivers/sensors/iim42652/tdk/iim42652/iim42652_conversion.h"

int main(void) {
    assert(fabsf(iim42652_gyro_raw_to_rad_s(1640, 0) - 1.745329f) < 0.00001f);
    assert(fabsf(iim42652_gyro_raw_to_rad_s(-1640, 0) + 1.745329f) < 0.00001f);
    assert(iim42652_gyro_raw_to_rad_s(0, 0) == 0.0f);
    assert(fabsf(iim42652_gyro_raw_to_rad_s(13100, 3) - 1.745329f) < 0.00001f);
    assert(fabsf(iim42652_gyro_raw_to_rad_s(20972, 7) - 0.174533f) < 0.00001f);
    assert(fabsf(iim42652_accel_raw_to_ms2(2048, 0) - 9.80665f) < 0.00001f);
    assert(fabsf(iim42652_accel_raw_to_ms2(-16384, 3) + 9.80665f) < 0.00001f);
    return 0;
}
