/*
 *   This file is part of astro.
 *
 *   astro is free software: you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation, either version 3 of the License, or
 *   (at your option) any later version.
 *
 *   astro is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License v3.0
 *   along with astro.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef OLED_LAYOUT_HPP
#define OLED_LAYOUT_HPP

#include <cstdint>

#include "oled_wrapper.hpp"

/**
 * OLEDLayout manages the OLED screen layout and positioning.
 * It provides high-level semantic methods for displaying different types of data.
 * All position calculations are handled internally, so callers only need to specify what to display.
 *
 * Each enabled GPS/IMU has its own full-screen page and independent cached data.
 * The page table controls availability, rendering, and navigation.
 */
class OLEDLayout {
   public:
    enum class View : uint8_t {
        MTK3333,
        UBLOX,
        TEMP_PRESSURE,
        BNO055,
        IIM42652,
        WIFI,
        COUNT,
    };

    OLEDLayout(OLEDWrapper* oled_wrapper);

    int init_screen();

    void display_gps(View view, double latitude, double longitude, double altitude, int satellites);
    void display_imu(View view, double x, double y, double z);
    void display_wifi_address(const char* address);

    void display_temperature_pressure(int temp_val1, int temp_val2, int press_val1, int press_val2);

    void display_status_message(const char* message);
    void display_wifi_waiting_message(const char* ssid);
    void display_agent_waiting_message();
    void show_startup_splash();
    void set_display_updates_enabled(bool enabled);
    void set_view(View view);
    void next_view();
    View get_view() const;
    void show_active_view();
    void draw_default_grid();

    void clear_screen();
    void finalize_screen();

   private:
    OLEDWrapper* oled_wrapper;
    volatile View active_view = View::MTK3333;
    bool display_updates_enabled = false;
    struct k_mutex display_mutex;

    struct Page {
        const char* title;
        bool enabled;
        void (OLEDLayout::*draw_layout)();
        void (OLEDLayout::*render_values)();
    };
    static const Page pages[];

    struct SensorValues {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        int satellites = -1;
        bool has_data = false;
    };
    SensorValues sensor_values[static_cast<uint8_t>(View::COUNT)];
    char wifi_address[16] = "";

    // Temperature/Pressure-only view constants
    static constexpr int TP_TITLE_X = 26;
    static constexpr int TP_TITLE_Y = 0;
    static constexpr int TP_TEMP_X = 24;
    static constexpr int TP_TEMP_Y = 24;
    static constexpr int TP_PRESS_X = 24;
    static constexpr int TP_PRESS_Y = 42;

    // Helper to print formatted text at a position
    void print_at_position(const char* text, int x, int y);
    void print_data_line(const char* text, int y);
    bool is_view_active(View view) const;
    void select_next_view_locked();
    void refresh_view_locked(View view);
    void show_active_view_locked();
    void draw_satellite_view_layout();
    void draw_temp_pressure_view_layout();
    void draw_imu_view_layout();
    void draw_wifi_view_layout();
    void render_satellite_values();
    void render_temp_pressure_values();
    void render_imu_values();
    void render_wifi_values();
    void draw_bitmap_1bpp(const uint8_t* bitmap, int width, int height, int x, int y);
    void draw_satellite_icon(int x, int y);
    void draw_temp_pressure_icon(int x, int y);
    void draw_wifi_icon(int x, int y);
    void draw_waiting_icon(int x, int y);

    int temp_val1_cache = 0;
    int temp_val2_cache = 0;
    int press_val1_cache = 0;
    int press_val2_cache = 0;
    bool has_temp_press_cache = false;
};

#endif  // OLED_LAYOUT_HPP
