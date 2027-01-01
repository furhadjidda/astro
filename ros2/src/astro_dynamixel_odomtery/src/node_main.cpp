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

#include <dynamixel_sdk/dynamixel_sdk.h>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

#include "motor_telemetry.hpp"

// Constants for Dynamixel and robot parameters
constexpr int DXL_ID_LEFT = 1;                        // Left motor ID
constexpr int DXL_ID_RIGHT = 2;                       // Right motor ID
constexpr int BAUDRATE = 57600;                       // Communication baud rate
constexpr char DEVICENAME[] = "/dev/dynamixel_u2d2";  // Device name for the U2D2 port
constexpr int TICKS_PER_REV = 4096;                   // Encoder ticks per revolution
constexpr float UPDATE_RATE = 10.0;                   // Update rate in Hz

/**
 * @class OdometryNode
 * @brief A ROS2 node for handling odometry using Dynamixel motors.
 *
 * This class subscribes to velocity commands, controls Dynamixel motors, and publishes odometry information.
 *
 * @details
 * The OdometryNode class initializes the Dynamixel motors, sets them to velocity mode, and enables torque.
 * It subscribes to the "cmd_vel" topic to receive velocity commands and publishes odometry information
 * on the "odom" topic. The node also broadcasts the transform between the "odom" and "base_footprint" frames.
 *
 * The class handles the following tasks:
 * - Initializing and configuring Dynamixel motors.
 * - Subscribing to velocity commands.
 * - Calculating and publishing odometry information.
 * - Broadcasting the transform between "odom" and "base_footprint".
 *
 * @note
 * The node assumes the use of two Dynamixel motors for differential drive.
 *
 * @param DEVICENAME The name of the device port for Dynamixel communication.
 * @param BAUDRATE The baud rate for Dynamixel communication.
 * @param DXL_ID_LEFT The ID of the left Dynamixel motor.
 * @param DXL_ID_RIGHT The ID of the right Dynamixel motor.
 * @param wheels.separation The distance between the two wheels.
 * @param wheels.radius The radius of the wheels.
 * @param TICKS_PER_REV The number of encoder ticks per revolution of the wheel.
 * @param UPDATE_RATE The rate at which odometry is updated (in Hz).
 */
class OdometryNode : public rclcpp::Node {
   public:
    /**
     * @brief Constructor for the OdometryNode class.
     *
     * This constructor initializes the ROS 2 node, sets up publishers and subscribers,
     * initializes the Dynamixel motors, and configures them for velocity control mode.
     * It also sets up a timer to periodically update the odometry.
     *
     * @details
     * - Initializes the node with the name "odometry_node".
     * - Initializes member variables for position (x_, y_, theta_) and previous encoder ticks (prev_left_ticks_,
     * prev_right_ticks_).
     * - Creates a publisher for the "odom" topic to publish odometry messages.
     * - Creates a subscriber for the "cmd_vel" topic to receive velocity commands.
     * - Initializes the TransformBroadcaster for broadcasting TF transforms.
     * - Initializes the Dynamixel port handler and packet handler.
     * - Opens the port and sets the baud rate for communication with the Dynamixel motors.
     * - Configures the left and right motors to velocity mode.
     * - Enables torque for both motors.
     * - Sets up a timer to call the updateOdometry function at a specified update rate.
     */
    OdometryNode() : Node("odometry_node"), x_(0.0), y_(0.0), theta_(0.0), prev_left_ticks_(0), prev_right_ticks_(0) {
        frame_prefix_ = this->declare_parameter<std::string>("frame_prefix", "");
        this->declare_parameter<bool>("publish_odom_tf", true);
        rcl_interfaces::msg::ParameterDescriptor wheel_parameter;
        wheel_parameter.read_only = true;
        wheel_separation_ = this->declare_parameter<double>("wheels.separation", 0.287, wheel_parameter);
        wheel_radius_ = this->declare_parameter<double>("wheels.radius", 0.033, wheel_parameter);
        if (!std::isfinite(wheel_separation_) || wheel_separation_ <= 0.0 || !std::isfinite(wheel_radius_) ||
            wheel_radius_ <= 0.0) {
            RCLCPP_ERROR(this->get_logger(), "Wheel separation and radius must be finite and positive");
            throw std::invalid_argument("Wheel separation and radius must be finite and positive");
        }
        RCLCPP_INFO(this->get_logger(), "Wheel separation: %.3f m, radius: %.3f m", wheel_separation_, wheel_radius_);

        rcl_interfaces::msg::ParameterDescriptor timeout_parameter;
        timeout_parameter.read_only = true;
        cmd_vel_timeout_ = this->declare_parameter<double>("cmd_vel_timeout", 0.5, timeout_parameter);
        if (!std::isfinite(cmd_vel_timeout_) || cmd_vel_timeout_ <= 0.0) {
            throw std::invalid_argument("cmd_vel_timeout must be finite and positive");
        }

        const bool enable_diagnostics = this->declare_parameter<bool>("enable_diagnostics", true);
        motor_temperature_warn_c_ = this->declare_parameter<double>("diagnostics.temperature_warn_c", -1.0);
        motor_load_warn_percent_ = this->declare_parameter<double>("diagnostics.load_warn_percent", -1.0);
        if (!std::isfinite(motor_temperature_warn_c_) || !std::isfinite(motor_load_warn_percent_) ||
            (motor_temperature_warn_c_ < 0 && motor_temperature_warn_c_ != -1) ||
            (motor_load_warn_percent_ < 0 && motor_load_warn_percent_ != -1)) {
            throw std::invalid_argument("Motor warning thresholds must be non-negative or -1");
        }

        odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        cmd_vel_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 1, std::bind(&OdometryNode::cmdVelCallback, this, std::placeholders::_1));
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        if (enable_diagnostics) {
            diagnostics_publisher_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
            diagnostics_timer_ = this->create_wall_timer(std::chrono::milliseconds(500),
                                                         std::bind(&OdometryNode::updateDiagnostics, this));
        }

        // Dynamixel initialization
        port_handler_ = dynamixel::PortHandler::getPortHandler(DEVICENAME);
        packet_handler_ = dynamixel::PacketHandler::getPacketHandler(2.0);

        if (!port_handler_->openPort()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open the port");
            throw std::runtime_error("Failed to open the port");
        }

        if (!port_handler_->setBaudRate(BAUDRATE)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set baud rate");
            throw std::runtime_error("Failed to set baud rate");
        }

        // Configure motors to velocity mode
        disableTorque(DXL_ID_LEFT);
        disableTorque(DXL_ID_RIGHT);
        configureMotorToVelocityMode(DXL_ID_LEFT);
        configureMotorToVelocityMode(DXL_ID_RIGHT);

        // Enable torque for both motors
        enableTorque(DXL_ID_LEFT);
        enableTorque(DXL_ID_RIGHT);

        last_odom_time_ = std::chrono::steady_clock::now();
        // Timer to update odometry
        timer_ = this->create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000 / UPDATE_RATE)),
                                         std::bind(&OdometryNode::updateOdometry, this));
        watchdog_timer_ =
            this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&OdometryNode::checkCommandTimeout, this));
    }

    /**
     * @brief Destructor for the OdometryNode class.
     *
     * This destructor is responsible for disabling the torque on the left and right Dynamixel motors
     * and closing the communication port. It ensures that the motors are properly shut down and the
     * port is closed when the OdometryNode object is destroyed.
     */
    ~OdometryNode() {
        stopMotors();
        disableTorque(DXL_ID_LEFT);
        disableTorque(DXL_ID_RIGHT);
        port_handler_->closePort();
    }

   private:
    struct MotorHealth {
        uint32_t failures = 0;
        int last_comm_result = COMM_SUCCESS;
        uint8_t last_packet_error = 0;
        bool control_valid = false;
        bool telemetry_valid = false;
        bool control_error = false;
        bool telemetry_error = false;
        bool torque_enabled = false;
        uint8_t hardware_error = 0;
        double load_percent = 0;
        double velocity_rpm = 0;
        double voltage_v = 0;
        uint8_t temperature_c = 0;
        std::chrono::steady_clock::time_point control_time;
        std::chrono::steady_clock::time_point telemetry_time;
    };

    void updateDiagnostics() {
        const size_t index = diagnostics_step_ % 2;
        const bool telemetry = (diagnostics_step_ / 2) % 2;
        diagnostics_step_ = (diagnostics_step_ + 1) % 4;
        const int id = index == 0 ? DXL_ID_LEFT : DXL_ID_RIGHT;
        auto& health = motor_health_[index];
        std::array<uint8_t, 21> data{};
        uint8_t packet_error = 0;
        const int result = packet_handler_->readTxRx(port_handler_, id, telemetry ? 126 : 64, telemetry ? 21 : 7,
                                                     data.data(), &packet_error);
        health.last_comm_result = result;
        health.last_packet_error = packet_error;
        (telemetry ? health.telemetry_error : health.control_error) = result != COMM_SUCCESS || packet_error != 0;
        if (result != COMM_SUCCESS || packet_error != 0) {
            ++health.failures;
            RCLCPP_WARN(this->get_logger(), "Dynamixel %d diagnostic read failed: %s, packet error %u", id,
                        packet_handler_->getTxRxResult(result), packet_error);
        } else if (telemetry) {
            const auto decoded = decodeMotorTelemetry(data);
            health.load_percent = decoded.load_percent;
            health.velocity_rpm = decoded.velocity_rpm;
            health.voltage_v = decoded.voltage_v;
            health.temperature_c = decoded.temperature_c;
            health.telemetry_valid = true;
            health.telemetry_time = std::chrono::steady_clock::now();
        } else {
            health.torque_enabled = data[0] != 0;
            health.hardware_error = data[6];
            health.control_valid = true;
            health.control_time = std::chrono::steady_clock::now();
        }

        diagnostic_msgs::msg::DiagnosticArray array;
        array.header.stamp = this->now();
        for (size_t i = 0; i < motor_health_.size(); ++i) {
            const auto& motor = motor_health_[i];
            diagnostic_msgs::msg::DiagnosticStatus status;
            const std::string robot =
                this->get_namespace() == std::string("/") ? "robot" : std::string(this->get_namespace()).substr(1);
            status.name = robot + "/motors/" + (i == 0 ? "left" : "right");
            status.hardware_id = robot + "/dynamixel/" + std::to_string(i == 0 ? DXL_ID_LEFT : DXL_ID_RIGHT);
            auto add = [&status](const std::string& key, const std::string& value) {
                diagnostic_msgs::msg::KeyValue entry;
                entry.key = key;
                entry.value = value;
                status.values.push_back(entry);
            };
            const auto now = std::chrono::steady_clock::now();
            const double control_age =
                motor.control_valid ? std::chrono::duration<double>(now - motor.control_time).count() : -1;
            const double telemetry_age =
                motor.telemetry_valid ? std::chrono::duration<double>(now - motor.telemetry_time).count() : -1;
            if (motor.control_error || motor.telemetry_error || motor.hardware_error) {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
                status.message = "Motor communication or hardware error";
            } else if (!motor.control_valid || !motor.telemetry_valid) {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
                status.message = "Waiting for motor telemetry";
            } else if (control_age > 5.0 || telemetry_age > 5.0) {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
                status.message = "Motor telemetry stale";
            } else if (!motor.torque_enabled ||
                       (motor_temperature_warn_c_ >= 0 && motor.temperature_c >= motor_temperature_warn_c_) ||
                       (motor_load_warn_percent_ >= 0 && std::abs(motor.load_percent) >= motor_load_warn_percent_)) {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
                status.message = "Motor torque disabled or warning threshold exceeded";
            } else {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
                status.message = "Motor telemetry available";
            }
            add("diagnostic_read_failures_total", std::to_string(motor.failures));
            add("last_communication_result", std::to_string(motor.last_comm_result));
            add("last_packet_error", std::to_string(motor.last_packet_error));
            add("control_age_s", control_age < 0 ? "unavailable" : std::to_string(control_age));
            add("telemetry_age_s", telemetry_age < 0 ? "unavailable" : std::to_string(telemetry_age));
            if (motor.control_valid) {
                add("torque_enabled", motor.torque_enabled ? "true" : "false");
                add("hardware_error_bits", std::to_string(motor.hardware_error));
            }
            if (motor.telemetry_valid) {
                add("reported_load_percent", std::to_string(motor.load_percent));
                add("velocity_rpm", std::to_string(motor.velocity_rpm));
                add("voltage_v", std::to_string(motor.voltage_v));
                add("temperature_c", std::to_string(motor.temperature_c));
            }
            array.status.push_back(std::move(status));
        }
        diagnostics_publisher_->publish(array);
    }

    /**
     * @brief Enables the torque for a specified motor.
     *
     * This function sends a command to enable the torque for the motor with the given ID.
     * It writes a value of 1 to the control table address 64 of the specified motor.
     *
     * @param motor_id The ID of the motor for which to enable torque.
     */
    void enableTorque(int motor_id) {
        int dxl_comm_result = packet_handler_->write1ByteTxRx(port_handler_, motor_id, 64, 1);
        RCLCPP_INFO(this->get_logger(), "Enabling torque for motor %d", motor_id);
        if (dxl_comm_result != COMM_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Failed to enable torque for motor %d", motor_id);
        }
    }

    /**
     * @brief Disables the torque for a specified motor.
     *
     * This function sends a command to disable the torque for the motor with the given ID.
     *
     * @param motor_id The ID of the motor for which to disable the torque.
     */
    void disableTorque(int motor_id) {
        int dxl_comm_result = packet_handler_->write1ByteTxRx(port_handler_, motor_id, 64, 0);
        RCLCPP_INFO(this->get_logger(), "Disabling torque for motor %d", motor_id);
        if (dxl_comm_result != COMM_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Failed to disable torque for motor %d", motor_id);
        }
    }

    /**
     * @brief Reads the current position (ticks) of the specified motor.
     *
     * This function communicates with the motor using the Dynamixel protocol to read
     * the current position value (in ticks) from the motor's control table.
     *
     * @param motor_id The ID of the motor to read the position from.
     * @param ticks Output position, updated only on success.
     * @return Whether the read succeeded.
     */
    bool readTicks(int motor_id, uint32_t& ticks) {
        uint32_t position = 0;
        uint8_t packet_error = 0;
        int dxl_comm_result = packet_handler_->read4ByteTxRx(port_handler_, motor_id, 132, &position, &packet_error);
        if (dxl_comm_result != COMM_SUCCESS || packet_error != 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to read position for motor %d: %s, packet error %u", motor_id,
                         packet_handler_->getTxRxResult(dxl_comm_result), packet_error);
            return false;
        }
        ticks = position;
        return true;
    }

    /**
     * @brief Calculate the signed difference between continuous 32-bit positions.
     *
     * @param current_ticks The current tick count from the encoder.
     * @param prev_ticks The previous tick count from the encoder.
     * @return The tick difference, assuming movement is less than 2^31 ticks.
     */
    int64_t calculateTickDifference(uint32_t current_ticks, uint32_t prev_ticks) {
        const uint32_t diff = current_ticks - prev_ticks;
        return diff < 0x80000000u ? static_cast<int64_t>(diff) : static_cast<int64_t>(diff) - (int64_t{1} << 32);
    }

    /**
     * @brief Converts a yaw angle to a quaternion representation.
     *
     * This function takes a yaw angle (rotation around the Z-axis) and converts it
     * to a quaternion, which is a common representation for 3D rotations in robotics
     * and computer graphics.
     *
     * @param yaw The yaw angle in radians.
     * @return geometry_msgs::msg::Quaternion The quaternion representation of the yaw angle.
     */
    geometry_msgs::msg::Quaternion yawToQuaternion(float yaw) {
        geometry_msgs::msg::Quaternion q;
        q.x = 0.0;
        q.y = 0.0;
        q.z = std::sin(yaw / 2);
        q.w = std::cos(yaw / 2);
        return q;
    }

    /**
     * @brief Callback function to handle velocity commands.
     *
     * This function is called whenever a new velocity command is received.
     * It calculates the individual wheel velocities based on the linear and
     * angular velocities from the command message and sets the goal velocities
     * for the left and right motors.
     *
     * @param msg A shared pointer to the received Twist message containing
     *            the linear and angular velocity commands.
     */
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        last_command_time_ = std::chrono::steady_clock::now();
        command_needs_stop_ = true;
        timeout_reported_ = false;
        // Calculate individual wheel velocities
        float linear_velocity = msg->linear.x;    // Forward/backward velocity
        float angular_velocity = msg->angular.z;  // Rotational velocity

        float left_wheel_velocity = linear_velocity - (wheel_separation_ / 2.0) * angular_velocity;
        float right_wheel_velocity = linear_velocity + (wheel_separation_ / 2.0) * angular_velocity;
        right_wheel_velocity *= -1;  // Reverse direction

        // Set goal velocities for the motors
        setGoalVelocity(DXL_ID_LEFT, left_wheel_velocity);
        setGoalVelocity(DXL_ID_RIGHT, right_wheel_velocity);
    }

    void checkCommandTimeout() {
        if (!command_needs_stop_ ||
            std::chrono::duration<double>(std::chrono::steady_clock::now() - last_command_time_).count() <
                cmd_vel_timeout_) {
            return;
        }
        if (!timeout_reported_) {
            RCLCPP_WARN(this->get_logger(), "cmd_vel timed out; stopping motors");
            timeout_reported_ = true;
        }
        if (stopMotors()) {
            command_needs_stop_ = false;
        }
    }

    bool stopMotors() {
        const bool left_stopped = setGoalVelocity(DXL_ID_LEFT, 0.0f);
        const bool right_stopped = setGoalVelocity(DXL_ID_RIGHT, 0.0f);
        return left_stopped && right_stopped;
    }

    /**
     * @brief Set the goal velocity for a specified motor.
     *
     * This function converts the desired velocity in meters per second (m/s) to the
     * corresponding raw value required by the Dynamixel motor and sends the command
     * to set the motor's velocity.
     *
     * @param motor_id The ID of the motor to set the velocity for.
     * @param velocity The desired velocity in meters per second (m/s).
     * @return Whether the write succeeded.
     */
    bool setGoalVelocity(int motor_id, float velocity) {
        // Convert velocity (m/s) to Dynamixel raw value (0.229 rpm per unit, XL430 spec)
        float rpm = velocity / (2 * M_PI * wheel_radius_) * 60;
        int raw_velocity = static_cast<int>(std::lround(rpm / 0.229f));

        // Clamp to XL430 valid range [-1023, 1023]
        constexpr int DXL_VEL_MAX = 1023;
        raw_velocity = std::max(-DXL_VEL_MAX, std::min(DXL_VEL_MAX, raw_velocity));

        // Cast to uint32_t: negative values are transmitted as two's complement,
        // which is what the Dynamixel protocol expects for reverse direction.
        uint8_t packet_error = 0;
        int dxl_comm_result = packet_handler_->write4ByteTxRx(port_handler_, motor_id, 104,
                                                              static_cast<uint32_t>(raw_velocity), &packet_error);
        if (dxl_comm_result != COMM_SUCCESS || packet_error != 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set velocity for motor %d: %s, packet error %u", motor_id,
                         packet_handler_->getTxRxResult(dxl_comm_result), packet_error);
            return false;
        }
        return true;
    }

    /**
     * @brief Configures the specified motor to operate in velocity mode.
     *
     * This function sends a command to the motor with the given ID to set it to velocity mode.
     * It uses the Dynamixel SDK to communicate with the motor and handle any communication errors.
     *
     * @param motor_id The ID of the motor to configure.
     */
    void configureMotorToVelocityMode(int motor_id) {
        uint8_t dxl_error = 0;
        int dxl_comm_result =
            packet_handler_->write1ByteTxRx(port_handler_, motor_id, 11, 1, &dxl_error);  // Velocity mode
        if (dxl_comm_result != COMM_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set velocity mode for motor %d: %s", motor_id,
                         packet_handler_->getTxRxResult(dxl_comm_result));
        } else if (dxl_error != 0) {
            RCLCPP_ERROR(this->get_logger(), "Dynamixel error for motor %d: %s", motor_id,
                         packet_handler_->getRxPacketError(dxl_error));
        } else {
            RCLCPP_INFO(this->get_logger(), "Motor %d set to velocity mode", motor_id);
        }
    }

    /**
     * @brief Updates the odometry based on encoder values.
     *
     * This function reads the encoder values from the left and right wheels,
     * calculates the distance traveled by each wheel, and updates the robot's
     * position (x_, y_) and orientation (theta_). It then publishes the updated
     * odometry information.
     *
     * The function performs the following steps:
     * 1. Reads the current encoder values for the left and right wheels.
     * 2. Calculates the difference in encoder ticks since the last update.
     * 3. Converts the tick differences to distances traveled by each wheel.
     * 4. Computes the average distance traveled and the change in orientation.
     * 5. Updates the robot's position and orientation.
     * 6. Publishes the updated odometry information.
     *
     * The encoder values are read using the readTicks function, and the tick
     * differences are calculated using the calculateTickDifference function.
     * The distances are calculated based on the wheel radius and the number of
     * ticks per revolution. The change in orientation is calculated based on
     * the wheel base.
     *
     * @note The right wheel's tick difference is negated to account for the
     *       reverse direction of the right wheel.
     */
    void updateOdometry() {
        // Read encoder values
        uint32_t left_ticks = 0;
        uint32_t right_ticks = 0;
        const bool left_valid = readTicks(DXL_ID_LEFT, left_ticks);
        const bool right_valid = readTicks(DXL_ID_RIGHT, right_ticks);
        if (!left_valid || !right_valid) {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (!encoder_baseline_valid_) {
            prev_left_ticks_ = left_ticks;
            prev_right_ticks_ = right_ticks;
            last_odom_time_ = now;
            encoder_baseline_valid_ = true;
            return;
        }
        const double elapsed = std::chrono::duration<double>(now - last_odom_time_).count();
        last_odom_time_ = now;

        // Calculate distances
        int64_t left_ticks_diff = calculateTickDifference(left_ticks, prev_left_ticks_);
        int64_t right_ticks_diff = calculateTickDifference(right_ticks, prev_right_ticks_);
        right_ticks_diff = -right_ticks_diff;  // Reverse direction
        prev_left_ticks_ = left_ticks;
        prev_right_ticks_ = right_ticks;

        float left_distance = (2 * M_PI * wheel_radius_ * left_ticks_diff) / TICKS_PER_REV;
        float right_distance = (2 * M_PI * wheel_radius_ * right_ticks_diff) / TICKS_PER_REV;

        float distance = (left_distance + right_distance) / 2.0;
        float delta_theta = (right_distance - left_distance) / wheel_separation_;

        theta_ += delta_theta;
        x_ += distance * std::cos(theta_);
        y_ += distance * std::sin(theta_);

        // Publish odometry
        publishOdometry(distance, delta_theta, elapsed);
    }

    /**
     * @brief Publishes the odometry information.
     *
     * This function creates and publishes an odometry message with the given distance and delta_theta.
     * The odometry message includes the position, orientation, and velocity of the robot.
     *
     * @param distance The distance traveled by the robot.
     * @param delta_theta The change in orientation of the robot.
     * @param elapsed Seconds since the previous successful encoder pair.
     */
    void publishOdometry(float distance, float delta_theta, double elapsed) {
        auto odom_msg = std::make_unique<nav_msgs::msg::Odometry>();
        odom_msg->header.stamp = this->get_clock()->now();
        odom_msg->header.frame_id = prefixedFrame("odom");
        odom_msg->child_frame_id = prefixedFrame("base_footprint");

        // Position
        odom_msg->pose.pose.position.x = x_;
        odom_msg->pose.pose.position.y = y_;
        odom_msg->pose.pose.position.z = 0.0;

        // Orientation
        odom_msg->pose.pose.orientation = yawToQuaternion(theta_);

        // Average velocity since the last successful pair of encoder reads.
        odom_msg->twist.twist.linear.x = distance / elapsed;
        odom_msg->twist.twist.angular.z = delta_theta / elapsed;

        odom_publisher_->publish(std::move(odom_msg));

        if (!this->get_parameter("publish_odom_tf").as_bool()) {
            return;
        }

        // Broadcast odom -> base_footprint TF; the URDF owns base_footprint -> base_link
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = this->get_clock()->now();
        tf_msg.header.frame_id = prefixedFrame("odom");
        tf_msg.child_frame_id = prefixedFrame("base_footprint");
        tf_msg.transform.translation.x = x_;
        tf_msg.transform.translation.y = y_;
        tf_msg.transform.translation.z = 0.0;
        tf_msg.transform.rotation = yawToQuaternion(theta_);
        tf_broadcaster_->sendTransform(tf_msg);
    }

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
    rclcpp::TimerBase::SharedPtr diagnostics_timer_;
    std::array<MotorHealth, 2> motor_health_{};
    size_t diagnostics_step_ = 0;
    double motor_temperature_warn_c_ = -1;
    double motor_load_warn_percent_ = -1;
    double cmd_vel_timeout_;
    std::chrono::steady_clock::time_point last_command_time_;
    std::chrono::steady_clock::time_point last_odom_time_;
    bool command_needs_stop_ = false;
    bool timeout_reported_ = false;
    std::string frame_prefix_;

    std::string prefixedFrame(const std::string& frame) const {
        if (frame_prefix_.empty() || frame.rfind(frame_prefix_, 0) == 0) {
            return frame;
        }
        return frame_prefix_ + frame;
    }

    dynamixel::PortHandler* port_handler_;
    dynamixel::PacketHandler* packet_handler_;

    double wheel_separation_, wheel_radius_;
    float x_, y_, theta_;
    uint32_t prev_left_ticks_, prev_right_ticks_;
    bool encoder_baseline_valid_ = false;
};

// Main function to initialize and run the ROS 2 node
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        auto node = std::make_shared<OdometryNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception: %s", e.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
