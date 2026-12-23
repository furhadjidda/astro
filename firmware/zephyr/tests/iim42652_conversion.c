/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <math.h>

#include "../astro_custom_modules/drivers/sensors/iim42652/tdk/iim42652/iim42652_conversion.h"

int main(void) {
    assert(fabsf(iim42652_gyro_raw_to_rad_s(1640, 16.4f) - 1.745329f) < 0.00001f);
    assert(fabsf(iim42652_gyro_raw_to_rad_s(-1640, 16.4f) + 1.745329f) < 0.00001f);
    assert(iim42652_gyro_raw_to_rad_s(0, 16.4f) == 0.0f);
    return 0;
}
