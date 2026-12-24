#pragma once

#include <array>
#include <cstdint>

struct MotorTelemetry {
    double load_percent;
    double velocity_rpm;
    double voltage_v;
    uint8_t temperature_c;
};

inline MotorTelemetry decodeMotorTelemetry(const std::array<uint8_t, 21>& data) {
    const uint16_t load = static_cast<uint16_t>(data[0] | (data[1] << 8));
    const uint32_t velocity = static_cast<uint32_t>(data[2]) |
                              (static_cast<uint32_t>(data[3]) << 8) |
                              (static_cast<uint32_t>(data[4]) << 16) |
                              (static_cast<uint32_t>(data[5]) << 24);
    return {
        (load < 0x8000 ? static_cast<int32_t>(load) : static_cast<int32_t>(load) - 0x10000) * 0.1,
        (velocity < 0x80000000U ? static_cast<int64_t>(velocity) :
         static_cast<int64_t>(velocity) - 0x100000000LL) * 0.229,
        (data[18] | (data[19] << 8)) * 0.1,
        data[20]
    };
}
