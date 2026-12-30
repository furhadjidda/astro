#pragma once

#include <array>
#include <cstdint>
#include <vector>

#define COMM_SUCCESS 0

namespace dynamixel {

struct FakeMotor {
    uint32_t position = 0;
    bool read_failure = false;
    uint8_t read_packet_error = 0;
    int stop_failures = 0;
};

struct FakeWrite {
    int id;
    uint32_t velocity;
    bool success;
};

inline std::array<FakeMotor, 3> motors{};
inline std::vector<FakeWrite> writes;

class PortHandler {
   public:
    static PortHandler* getPortHandler(const char*) {
        static PortHandler handler;
        return &handler;
    }
    bool openPort() { return true; }
    bool setBaudRate(int) { return true; }
    void closePort() {}
};

class PacketHandler {
   public:
    static PacketHandler* getPacketHandler(double) {
        static PacketHandler handler;
        return &handler;
    }
    int write1ByteTxRx(PortHandler*, int, int, uint8_t, uint8_t* = nullptr) { return COMM_SUCCESS; }
    int write4ByteTxRx(PortHandler*, int id, int, uint32_t velocity, uint8_t* error) {
        *error = 0;
        auto& motor = motors[id];
        const bool success = velocity != 0 || motor.stop_failures == 0;
        if (!success) {
            --motor.stop_failures;
        }
        writes.push_back({id, velocity, success});
        return success ? COMM_SUCCESS : -1;
    }
    int read4ByteTxRx(PortHandler*, int id, int, uint32_t* position, uint8_t* error) {
        const auto& motor = motors[id];
        *position = motor.position;
        *error = motor.read_packet_error;
        return motor.read_failure ? -1 : COMM_SUCCESS;
    }
    int readTxRx(PortHandler*, int, int, int, uint8_t*, uint8_t*) { return COMM_SUCCESS; }
    const char* getTxRxResult(int result) { return result == COMM_SUCCESS ? "success" : "failure"; }
    const char* getRxPacketError(uint8_t) { return "packet error"; }
};

}  // namespace dynamixel
