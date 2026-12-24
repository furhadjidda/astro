#include <gtest/gtest.h>

#include "../src/motor_telemetry.hpp"

TEST(MotorTelemetry, DecodesSignedValuesAndUnits) {
    std::array<uint8_t, 21> bytes{};
    bytes[0] = 0x85;
    bytes[1] = 0xff;  // -123, or -12.3% load
    bytes[2] = 0xfe;
    bytes[3] = 0xff;
    bytes[4] = 0xff;
    bytes[5] = 0xff;  // -2 velocity units
    bytes[18] = 121;
    bytes[20] = 42;
    const auto decoded = decodeMotorTelemetry(bytes);
    EXPECT_NEAR(decoded.load_percent, -12.3, 1e-9);
    EXPECT_NEAR(decoded.velocity_rpm, -0.458, 1e-9);
    EXPECT_NEAR(decoded.voltage_v, 12.1, 1e-9);
    EXPECT_EQ(decoded.temperature_c, 42);
}

TEST(MotorTelemetry, DecodesPositiveValues) {
    std::array<uint8_t, 21> bytes{};
    bytes[0] = 0xe8;
    bytes[1] = 0x03;
    bytes[2] = 10;
    bytes[18] = 0x2c;
    bytes[19] = 0x01;
    bytes[20] = 70;
    const auto decoded = decodeMotorTelemetry(bytes);
    EXPECT_NEAR(decoded.load_percent, 100.0, 1e-9);
    EXPECT_NEAR(decoded.velocity_rpm, 2.29, 1e-9);
    EXPECT_NEAR(decoded.voltage_v, 30.0, 1e-9);
    EXPECT_EQ(decoded.temperature_c, 70);
}
