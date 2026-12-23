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

#include "oled_layout.hpp"

#include <errno.h>

#include <cstdio>
#include <cstring>

namespace {
constexpr uint8_t SATELLITE_ICON_14X10[] = {
    0b00001111, 0b00000000, 0b11011111, 0b11101100, 0b11011111, 0b11101100, 0b11111111,
    0b11111100, 0b11011111, 0b11101100, 0b11001111, 0b11001100, 0b00000111, 0b10000000,
    0b00001111, 0b11000000, 0b00011100, 0b11100000, 0b00110000, 0b00110000,
};

constexpr uint8_t TEMP_PRESS_ICON_16X16[] = {
    0b00000110, 0b00000000, 0b00001111, 0b00011000, 0b00001111, 0b00111100, 0b00001111, 0b00011000,
    0b00001111, 0b00000000, 0b00001111, 0b00011000, 0b00001111, 0b00111100, 0b00001111, 0b01111110,
    0b00001111, 0b00111100, 0b00011111, 0b00011000, 0b00011111, 0b00000000, 0b00111111, 0b10000000,
    0b00111111, 0b10000000, 0b00111111, 0b10000000, 0b00011111, 0b00000000, 0b00001111, 0b00000000,
};

constexpr uint8_t WIFI_ICON_24X16[] = {
    0b00000000, 0b01111110, 0b00000000, 0b00000001, 0b11111111, 0b00000000, 0b00000011, 0b10000001,
    0b10000000, 0b00000110, 0b00000000, 0b11000000, 0b00001100, 0b01111110, 0b01100000, 0b00011000,
    0b11111111, 0b00110000, 0b00110001, 0b10000001, 0b10011000, 0b01100011, 0b00000000, 0b11001100,
    0b00000110, 0b00000000, 0b01100000, 0b00001100, 0b00111100, 0b00110000, 0b00000000, 0b01111110,
    0b00000000, 0b00000000, 0b00011000, 0b00000000, 0b00000000, 0b00111100, 0b00000000, 0b00000000,
    0b00111100, 0b00000000, 0b00000000, 0b00011000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,
};

constexpr uint8_t WAITING_ICON_16X16[] = {
    0b00000111, 0b11100000, 0b00011000, 0b00011000, 0b00100000, 0b00000100, 0b01000011, 0b11000010,
    0b01000100, 0b00100010, 0b10001000, 0b00010001, 0b10001000, 0b00010001, 0b10001000, 0b00010001,
    0b10001000, 0b11010001, 0b10001000, 0b01010001, 0b10001000, 0b00110001, 0b01000100, 0b00000010,
    0b01000011, 0b00000100, 0b00100000, 0b00001000, 0b00011000, 0b00110000, 0b00000111, 0b11000000,
};
}  // namespace

LOG_MODULE_REGISTER(oled_layout, LOG_LEVEL_INF);

const OLEDLayout::Page OLEDLayout::pages[] = {
    {"GPS MTK3333", DT_NODE_HAS_STATUS(DT_ALIAS(gnss), okay), &OLEDLayout::draw_satellite_view_layout,
     &OLEDLayout::render_satellite_values},
    {"GPS u-blox", DT_NODE_HAS_STATUS(DT_ALIAS(ubloxgnss), okay), &OLEDLayout::draw_satellite_view_layout,
     &OLEDLayout::render_satellite_values},
    {"TEMP & PRESS", true, &OLEDLayout::draw_temp_pressure_view_layout, &OLEDLayout::render_temp_pressure_values},
    {"IMU BNO055", DT_NODE_HAS_STATUS(DT_NODELABEL(bno055), okay), &OLEDLayout::draw_imu_view_layout,
     &OLEDLayout::render_imu_values},
    {"IMU IIM42652", DT_NODE_HAS_STATUS(DT_NODELABEL(iim42652), okay), &OLEDLayout::draw_imu_view_layout,
     &OLEDLayout::render_imu_values},
    {"Wi-Fi", IS_ENABLED(CONFIG_MICROROS_TRANSPORT_UDP), &OLEDLayout::draw_wifi_view_layout,
     &OLEDLayout::render_wifi_values},
};

OLEDLayout::OLEDLayout(OLEDWrapper* oled_wrapper) : oled_wrapper(oled_wrapper) {
    static_assert(sizeof(pages) / sizeof(pages[0]) == static_cast<uint8_t>(View::COUNT),
                  "Every OLED view needs a page table entry");
    k_mutex_init(&display_mutex);
    if (!pages[static_cast<uint8_t>(active_view)].enabled) {
        select_next_view_locked();
    }
}

int OLEDLayout::init_screen() {
    if (oled_wrapper == nullptr) {
        return -ENODEV;
    }
    return oled_wrapper->init();
}

void OLEDLayout::set_display_updates_enabled(bool enabled) {
    k_mutex_lock(&display_mutex, K_FOREVER);
    display_updates_enabled = enabled && (oled_wrapper != nullptr) && oled_wrapper->is_available();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::print_at_position(const char* text, int x, int y) {
    if (oled_wrapper != nullptr && text != nullptr) {
        oled_wrapper->print(text, x, y);
    }
}

void OLEDLayout::print_data_line(const char* text, int y) {
    // Twenty 6-pixel characters fit without wrapping on the 128-pixel display.
    char line[21];
    snprintf(line, sizeof(line), "%-20.20s", text);
    print_at_position(line, 2, y);
}

bool OLEDLayout::is_view_active(View view) const { return active_view == view; }

void OLEDLayout::set_view(View view) {
    if (static_cast<uint8_t>(view) >= static_cast<uint8_t>(View::COUNT)) {
        LOG_ERR("Invalid OLED view: %u", static_cast<unsigned>(view));
        return;
    }
    k_mutex_lock(&display_mutex, K_FOREVER);
    active_view = view;
    if (!pages[static_cast<uint8_t>(active_view)].enabled) {
        select_next_view_locked();
    }
    show_active_view_locked();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::select_next_view_locked() {
    for (uint8_t i = 0; i < static_cast<uint8_t>(View::COUNT); ++i) {
        const auto next = (static_cast<uint8_t>(active_view) + 1U) % static_cast<uint8_t>(View::COUNT);
        active_view = static_cast<View>(next);
        if (pages[next].enabled) {
            return;
        }
    }
}

void OLEDLayout::next_view() {
    k_mutex_lock(&display_mutex, K_FOREVER);
    select_next_view_locked();
    show_active_view_locked();
    k_mutex_unlock(&display_mutex);
}

OLEDLayout::View OLEDLayout::get_view() const { return active_view; }

void OLEDLayout::show_active_view() {
    k_mutex_lock(&display_mutex, K_FOREVER);
    show_active_view_locked();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::show_active_view_locked() {
    if (oled_wrapper == nullptr || !display_updates_enabled) {
        return;
    }

    oled_wrapper->clear();

    const auto& page = pages[static_cast<uint8_t>(active_view)];
    (this->*page.draw_layout)();
    (this->*page.render_values)();

    oled_wrapper->finalize();
}

void OLEDLayout::draw_satellite_view_layout() {
    print_at_position(pages[static_cast<uint8_t>(active_view)].title, 2, 0);
    draw_satellite_icon(110, 0);
}

void OLEDLayout::draw_temp_pressure_view_layout() {
    print_at_position("TEMP & PRESS", TP_TITLE_X, TP_TITLE_Y);
    draw_temp_pressure_icon(2, TP_TEMP_Y - 4);
}

void OLEDLayout::draw_imu_view_layout() {
    print_at_position(pages[static_cast<uint8_t>(active_view)].title, 2, 0);
    print_at_position(active_view == View::BNO055 ? "Orientation (quat)" : "Accel (m/s^2)", 2, 12);
}

void OLEDLayout::render_satellite_values() {
    const auto& values = sensor_values[static_cast<uint8_t>(active_view)];
    char buffer[32] = {};
    if (!values.has_data) {
        print_data_line("Sats: --", 12);
        print_data_line("Lat: --", 24);
        print_data_line("Lon: --", 36);
        print_data_line("Alt: --", 48);
        return;
    }
    snprintf(buffer, sizeof(buffer), "Sats: %d", values.satellites);
    print_data_line(buffer, 12);
    snprintf(buffer, sizeof(buffer), "Lat: %+.6f", values.x);
    print_data_line(buffer, 24);
    snprintf(buffer, sizeof(buffer), "Lon: %+.6f", values.y);
    print_data_line(buffer, 36);
    snprintf(buffer, sizeof(buffer), "Alt: %.1f m", values.z);
    print_data_line(buffer, 48);
}

void OLEDLayout::render_temp_pressure_values() {
    char buffer[32] = {0};

    if (!has_temp_press_cache) {
        print_at_position("T: --.-- C", TP_TEMP_X, TP_TEMP_Y);
        print_at_position("P: ----.--k", TP_PRESS_X, TP_PRESS_Y);
        return;
    }

    snprintf(buffer, sizeof(buffer), "T:%d.%02d C", temp_val1_cache,
             temp_val2_cache >= 0 ? temp_val2_cache / 10000 : -temp_val2_cache / 10000);
    print_at_position("           ", TP_TEMP_X, TP_TEMP_Y);
    print_at_position(buffer, TP_TEMP_X, TP_TEMP_Y);

    snprintf(buffer, sizeof(buffer), "P:%d.%02dk", press_val1_cache,
             press_val2_cache >= 0 ? press_val2_cache / 10000 : -press_val2_cache / 10000);
    print_at_position("           ", TP_PRESS_X, TP_PRESS_Y);
    print_at_position(buffer, TP_PRESS_X, TP_PRESS_Y);
}

void OLEDLayout::render_imu_values() {
    const auto& values = sensor_values[static_cast<uint8_t>(active_view)];
    char buffer[32] = {};
    if (!values.has_data) {
        print_data_line("X: --", 24);
        print_data_line("Y: --", 36);
        print_data_line("Z: --", 48);
        return;
    }

    snprintf(buffer, sizeof(buffer), "X: %+.3f", values.x);
    print_data_line(buffer, 24);
    snprintf(buffer, sizeof(buffer), "Y: %+.3f", values.y);
    print_data_line(buffer, 36);
    snprintf(buffer, sizeof(buffer), "Z: %+.3f", values.z);
    print_data_line(buffer, 48);
}

void OLEDLayout::draw_wifi_view_layout() {
    print_at_position("Wi-Fi", 2, 0);
    draw_wifi_icon(100, 0);
}

void OLEDLayout::render_wifi_values() {
    print_at_position("IPv4 address", 2, 24);
    print_data_line(wifi_address[0] != '\0' ? wifi_address : "Not connected", 40);
}

void OLEDLayout::refresh_view_locked(View view) {
    if (display_updates_enabled && is_view_active(view)) {
        (this->*pages[static_cast<uint8_t>(view)].render_values)();
        oled_wrapper->finalize();
    }
}

void OLEDLayout::display_gps(View view, double latitude, double longitude, double altitude, int satellites) {
    if (view != View::MTK3333 && view != View::UBLOX) {
        LOG_ERR("Invalid GPS view: %u", static_cast<unsigned>(view));
        return;
    }
    k_mutex_lock(&display_mutex, K_FOREVER);
    auto& values = sensor_values[static_cast<uint8_t>(view)];
    values.x = latitude;
    values.y = longitude;
    values.z = altitude;
    values.satellites = satellites;
    values.has_data = true;
    refresh_view_locked(view);
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::display_imu(View view, double x, double y, double z) {
    if (view != View::BNO055 && view != View::IIM42652) {
        LOG_ERR("Invalid IMU view: %u", static_cast<unsigned>(view));
        return;
    }
    k_mutex_lock(&display_mutex, K_FOREVER);
    auto& values = sensor_values[static_cast<uint8_t>(view)];
    values.x = x;
    values.y = y;
    values.z = z;
    values.has_data = true;
    refresh_view_locked(view);
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::display_wifi_address(const char* address) {
    k_mutex_lock(&display_mutex, K_FOREVER);
    const char* text = address != nullptr ? address : "";
    if (strcmp(wifi_address, text) != 0) {
        snprintf(wifi_address, sizeof(wifi_address), "%s", text);
        refresh_view_locked(View::WIFI);
    }
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::display_temperature_pressure(int temp_val1, int temp_val2, int press_val1, int press_val2) {
    k_mutex_lock(&display_mutex, K_FOREVER);
    temp_val1_cache = temp_val1;
    temp_val2_cache = temp_val2;
    press_val1_cache = press_val1;
    press_val2_cache = press_val2;
    has_temp_press_cache = true;

    if (!display_updates_enabled || !is_view_active(View::TEMP_PRESSURE)) {
        k_mutex_unlock(&display_mutex);
        return;
    }

    render_temp_pressure_values();
    oled_wrapper->finalize();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::display_status_message(const char* message) {
    k_mutex_lock(&display_mutex, K_FOREVER);
    if (oled_wrapper == nullptr) {
        k_mutex_unlock(&display_mutex);
        return;
    }
    oled_wrapper->clear();
    print_at_position(message, 0, 0);
    oled_wrapper->finalize();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::display_wifi_waiting_message(const char* ssid) {
    k_mutex_lock(&display_mutex, K_FOREVER);
    if (oled_wrapper == nullptr) {
        k_mutex_unlock(&display_mutex);
        return;
    }

    char line1[32] = {0};
    char line2[32] = {0};

    if (ssid != nullptr && ssid[0] != '\0') {
        snprintf(line1, sizeof(line1), "Waiting for Wifi");
        snprintf(line2, sizeof(line2), "'%s'...", ssid);
    } else {
        snprintf(line1, sizeof(line1), "Waiting for Wifi...");
    }

    oled_wrapper->clear();
    draw_wifi_icon(52, 6);
    print_at_position(line1, 12, 40);
    if (line2[0] != '\0') {
        print_at_position(line2, 26, 52);
    }
    oled_wrapper->finalize();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::display_agent_waiting_message() {
    k_mutex_lock(&display_mutex, K_FOREVER);
    if (oled_wrapper == nullptr) {
        k_mutex_unlock(&display_mutex);
        return;
    }

    oled_wrapper->clear();
    draw_waiting_icon(56, 8);
    if (wifi_address[0] != '\0') {
        print_at_position(wifi_address, 2, 28);
    }
    print_at_position("Waiting for", 28, 42);
    print_at_position("ROS Agent", 34, 54);
    oled_wrapper->finalize();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::show_startup_splash() {
    k_mutex_lock(&display_mutex, K_FOREVER);
    if (oled_wrapper == nullptr) {
        k_mutex_unlock(&display_mutex);
        return;
    }

    // Monochrome splash inspired by astro.jpeg (rover body, wheels, and logo mark).
    oled_wrapper->clear();

    // Rover body
    oled_wrapper->draw_rectangle(18, 9, 110, 37);
    oled_wrapper->draw_horizontal_line(20, 24, 103);

    // Wheels
    oled_wrapper->draw_circle(29, 49, 10);
    oled_wrapper->draw_circle(56, 49, 10);
    oled_wrapper->draw_circle(82, 49, 10);
    oled_wrapper->draw_circle(108, 49, 10);
    oled_wrapper->draw_circle(29, 49, 4);
    oled_wrapper->draw_circle(56, 49, 4);
    oled_wrapper->draw_circle(82, 49, 4);
    oled_wrapper->draw_circle(108, 49, 4);

    // Axle and suspension bars
    oled_wrapper->draw_horizontal_line(43, 30, 107);
    oled_wrapper->draw_horizontal_line(45, 30, 107);

    // Antenna
    oled_wrapper->draw_vertical_line(100, 1, 9);
    oled_wrapper->draw_rectangle(98, 0, 102, 2);

    // Orbit mark on the body
    oled_wrapper->draw_circle(61, 20, 7);
    for (int i = 0; i < 13; ++i) {
        oled_wrapper->draw_point(55 + i, 26 - i / 2);
    }

    oled_wrapper->print("astro", 46, 28);
    oled_wrapper->finalize();
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::draw_default_grid() {
    k_mutex_lock(&display_mutex, K_FOREVER);
    if (oled_wrapper != nullptr && display_updates_enabled) {
        show_active_view_locked();
    }
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::clear_screen() {
    k_mutex_lock(&display_mutex, K_FOREVER);
    if (oled_wrapper != nullptr) {
        oled_wrapper->clear();
    }
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::finalize_screen() {
    k_mutex_lock(&display_mutex, K_FOREVER);
    if (oled_wrapper != nullptr) {
        oled_wrapper->finalize();
    }
    k_mutex_unlock(&display_mutex);
}

void OLEDLayout::draw_bitmap_1bpp(const uint8_t* bitmap, int width, int height, int x, int y) {
    if (oled_wrapper == nullptr || bitmap == nullptr) {
        return;
    }

    const int row_stride_bytes = (width + 7) / 8;
    for (int row = 0; row < height; ++row) {
        for (int col = 0; col < width; ++col) {
            const int byte_index = row * row_stride_bytes + (col / 8);
            const uint8_t bit_mask = static_cast<uint8_t>(0x80U >> (col % 8));
            if ((bitmap[byte_index] & bit_mask) != 0U) {
                oled_wrapper->draw_point(x + col, y + row);
            }
        }
    }
}

void OLEDLayout::draw_satellite_icon(int x, int y) { draw_bitmap_1bpp(SATELLITE_ICON_14X10, 14, 10, x, y); }

void OLEDLayout::draw_temp_pressure_icon(int x, int y) { draw_bitmap_1bpp(TEMP_PRESS_ICON_16X16, 16, 16, x, y); }

void OLEDLayout::draw_wifi_icon(int x, int y) { draw_bitmap_1bpp(WIFI_ICON_24X16, 24, 16, x, y); }

void OLEDLayout::draw_waiting_icon(int x, int y) { draw_bitmap_1bpp(WAITING_ICON_16X16, 16, 16, x, y); }
