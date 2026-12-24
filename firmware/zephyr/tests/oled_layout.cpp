#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <utility>
#include <vector>

// Compile the real layout with a recording OLED and minimal Zephyr shims.
#define OLED_WRAPPER_HPP
#define DT_ALIAS(name) name
#define DT_NODELABEL(name) name
#define TEST_NODE_ENABLED(node) ENABLED_##node
#define DT_NODE_HAS_STATUS(node, status) TEST_NODE_ENABLED(node)
#define ENABLED_gnss ((SENSOR_MASK & 1) != 0)
#define ENABLED_ubloxgnss ((SENSOR_MASK & 2) != 0)
#define ENABLED_bno055 ((SENSOR_MASK & 4) != 0)
#define ENABLED_iim42652 ((SENSOR_MASK & 8) != 0)
#define IS_ENABLED(config) (config)
#define LOG_LEVEL_INF 0
#define LOG_MODULE_REGISTER(...)
#define LOG_ERR(...) (++logged_errors)

static int logged_errors = 0;
struct k_mutex {};
constexpr int K_FOREVER = 0;
static void k_mutex_init(k_mutex*) {}
static void k_mutex_lock(k_mutex*, int) {}
static void k_mutex_unlock(k_mutex*) {}

class OLEDWrapper {
   public:
    std::map<std::pair<int, int>, std::string> text;
    int clears = 0;
    int frames = 0;
    int partitions = 0;
    bool available = true;

    int init() { return 0; }
    bool is_available() const { return available; }
    void clear() {
        text.clear();
        ++clears;
    }
    void finalize() { ++frames; }
    void print(const char* message, int x, int y) {
        assert(x >= 0 && x + std::string(message).size() * 6 <= 128);
        assert(y >= 0 && y + 8 <= 64);
        text[{x, y}] = message;
    }
    void draw_point(int x, int y) { assert(x >= 0 && x < 128 && y >= 0 && y < 64); }
    void draw_vertical_line(int, int, int) { ++partitions; }
    void draw_horizontal_line(int, int, int) {}
    void draw_rectangle(int, int, int, int) {}
    void draw_circle(int, int, int) {}

    std::string at(int x, int y) const { return text.at({x, y}); }
};

#include "../astro_mcu_software/src/oled_layout.cpp"

using View = OLEDLayout::View;

static bool enabled(View view) {
    switch (view) {
        case View::MTK3333:
            return ENABLED_gnss;
        case View::UBLOX:
            return ENABLED_ubloxgnss;
        case View::BNO055:
            return ENABLED_bno055;
        case View::IIM42652:
            return ENABLED_iim42652;
        case View::WIFI:
            return CONFIG_MICROROS_TRANSPORT_UDP;
        case View::TEMP_PRESSURE:
            return true;
        default:
            return false;
    }
}

static void check_navigation_and_caches() {
    OLEDWrapper oled;
    OLEDLayout layout(&oled);
    layout.display_gps(View::MTK3333, -90.0, -180.0, -1234.5, 12);
    layout.display_gps(View::UBLOX, 89.0, 179.0, 9876.5, 34);
    layout.display_imu(View::BNO055, 0.125, -0.250, 1.0);
    layout.display_imu(View::IIM42652, -156.789, 0.0, 9.807);
    layout.display_temperature_pressure(23, 450000, 101, 320000);
    layout.display_wifi_address("255.255.255.255");
    assert(oled.frames == 0);

    std::vector<View> expected;
    for (View view : {View::MTK3333, View::UBLOX, View::TEMP_PRESSURE, View::BNO055, View::IIM42652, View::WIFI}) {
        if (enabled(view)) {
            expected.push_back(view);
        }
    }
    layout.set_display_updates_enabled(true);
    layout.show_active_view();
    for (int cycle = 0; cycle < 2; ++cycle) {
        for (View view : expected) {
            assert(layout.get_view() == view);
            switch (view) {
                case View::MTK3333:
                    assert(oled.at(2, 0) == "GPS MTK3333");
                    assert(oled.at(2, 12).find("Sats: 12") == 0);
                    assert(oled.at(2, 24).find("Lat: -90.000000") == 0);
                    assert(oled.at(2, 36).find("Lon: -180.000000") == 0);
                    break;
                case View::UBLOX:
                    assert(oled.at(2, 0) == "GPS u-blox");
                    assert(oled.at(2, 12).find("Sats: 34") == 0);
                    assert(oled.at(2, 24).find("Lat: +89.000000") == 0);
                    break;
                case View::BNO055:
                    assert(oled.at(2, 0) == "IMU BNO055");
                    assert(oled.at(2, 12) == "Orientation (quat)");
                    assert(oled.at(2, 24).find("X: +0.125") == 0);
                    break;
                case View::IIM42652:
                    assert(oled.at(2, 0) == "IMU IIM42652");
                    assert(oled.at(2, 12) == "Accel (m/s^2)");
                    assert(oled.at(2, 24).find("X: -156.789") == 0);
                    assert(oled.at(2, 48).find("Z: +9.807") == 0);
                    break;
                case View::TEMP_PRESSURE:
                    assert(oled.at(26, 0) == "TEMP & PRESS");
                    assert(oled.at(24, 24) == "T:23.45 C");
                    assert(oled.at(24, 42) == "P:101.32k");
                    break;
                case View::WIFI:
                    assert(oled.at(2, 40).find("255.255.255.255") == 0);
                    break;
                default:
                    assert(false);
            }
            layout.next_view();
        }
    }
    assert(oled.partitions == 0);

    for (View view : {View::MTK3333, View::UBLOX, View::BNO055, View::IIM42652, View::WIFI}) {
        if (!enabled(view)) {
            layout.set_view(view);
            assert(enabled(layout.get_view()));
            assert(layout.get_view() != view);
        }
    }
    const View before = layout.get_view();
    layout.set_view(View::COUNT);
    layout.set_view(static_cast<View>(255));
    layout.display_gps(View::COUNT, 0, 0, 0, 0);
    layout.display_imu(View::WIFI, 0, 0, 0);
    assert(layout.get_view() == before);
    assert(logged_errors == 4);
}

static void check_live_updates_and_placeholders() {
    OLEDWrapper oled;
    OLEDLayout layout(&oled);
    layout.set_display_updates_enabled(true);
    for (View view : {View::MTK3333, View::UBLOX, View::BNO055, View::IIM42652}) {
        if (!enabled(view)) {
            continue;
        }
        layout.set_view(view);
        assert(oled.at(2, 24).find("--") != std::string::npos);
        const int clears = oled.clears;
        if (view == View::MTK3333 || view == View::UBLOX) {
            layout.display_gps(view, -90, -180, 12345, 99);
            layout.display_gps(view, 1, 2, 3, 4);
            assert(oled.at(2, 12) == "Sats: 4             ");
        } else {
            layout.display_imu(view, -123.456, 0, 0);
            layout.display_imu(view, 1, 2, 3);
            assert(oled.at(2, 24) == "X: +1.000           ");
        }
        assert(oled.clears == clears);
    }

    layout.set_view(View::TEMP_PRESSURE);
    const int frames = oled.frames;
    layout.display_gps(View::MTK3333, 10, 20, 30, 40);
    layout.display_imu(View::IIM42652, 4, 5, 6);
    layout.display_wifi_address("192.168.100.200");
    assert(oled.frames == frames);
    if (enabled(View::WIFI)) {
        layout.set_view(View::WIFI);
        layout.display_wifi_address("10.0.0.1");
        assert(oled.at(2, 40) == "10.0.0.1            ");
        const int unchanged = oled.frames;
        layout.display_wifi_address("10.0.0.1");
        assert(oled.frames == unchanged);
        layout.display_wifi_address(nullptr);
        assert(oled.at(2, 40) == "Not connected       ");
    }
    layout.display_wifi_address("192.168.1.2");
    layout.display_agent_waiting_message();
    assert(oled.at(2, 28) == "192.168.1.2");
}

int main() {
    check_navigation_and_caches();
    check_live_updates_and_placeholders();
    OLEDLayout no_display(nullptr);
    assert(no_display.init_screen() == -ENODEV);
    no_display.set_display_updates_enabled(true);
    no_display.show_active_view();
    no_display.next_view();
    std::puts("OLED layout tests passed");
}
