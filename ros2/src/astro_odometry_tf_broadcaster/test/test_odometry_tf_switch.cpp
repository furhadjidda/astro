#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>

#define main odometry_tf_node_main
#include "../src/odometry_tf_broadcaster.cpp"
#undef main

using namespace std::chrono_literals;

TEST(OdometryTfSwitch, StopsAndResumesBroadcasting) {
    const auto ns = "/odom_tf_test_" + std::to_string(getpid());
    const auto namespace_remap = "__ns:=" + ns;
    const auto tf_remap = "/tf:=" + ns + "/tf";
    const char* args[] = {"test", "--ros-args", "-r", namespace_remap.c_str(), "-r", tf_remap.c_str()};
    rclcpp::init(static_cast<int>(sizeof(args) / sizeof(args[0])), args);
    auto broadcaster = std::make_shared<FramePublisher>();
    auto observer = std::make_shared<rclcpp::Node>("observer");
    auto publisher = observer->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    size_t transforms = 0;
    auto subscription = observer->create_subscription<tf2_msgs::msg::TFMessage>(
        "tf", 10, [&transforms](const tf2_msgs::msg::TFMessage& msg) { transforms += msg.transforms.size(); });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(broadcaster);
    executor.add_node(observer);
    nav_msgs::msg::Odometry msg;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_footprint";
    msg.pose.pose.orientation.w = 1.0;
    const auto send_for = [&](std::chrono::milliseconds duration) {
        const auto end = std::chrono::steady_clock::now() + duration;
        do {
            publisher->publish(msg);
            executor.spin_some();
            std::this_thread::sleep_for(10ms);
        } while (std::chrono::steady_clock::now() < end);
        executor.spin_some();
    };

    send_for(350ms);
    EXPECT_GT(transforms, 0u);
    EXPECT_TRUE(broadcaster->set_parameter(rclcpp::Parameter("publish_odom_tf", false)).successful);
    send_for(100ms);
    const auto stopped_count = transforms;
    send_for(250ms);
    EXPECT_EQ(transforms, stopped_count);
    EXPECT_TRUE(broadcaster->set_parameter(rclcpp::Parameter("publish_odom_tf", true)).successful);
    send_for(250ms);
    EXPECT_GT(transforms, stopped_count);
    executor.remove_node(broadcaster);
    executor.remove_node(observer);
    subscription.reset();
    broadcaster.reset();
    observer.reset();
    rclcpp::shutdown();
}
