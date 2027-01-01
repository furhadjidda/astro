#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>

#define main odometry_node_main
#include "../src/node_main.cpp"
#undef main

using namespace std::chrono_literals;

class DriverSafety : public ::testing::Test {
   protected:
    static void SetUpTestSuite() {
        const auto test_namespace = "/driver_safety_test_" + std::to_string(getpid());
        const auto namespace_remap = "__ns:=" + test_namespace;
        const auto tf_remap = "/tf:=" + test_namespace + "/tf";
        const auto tf_static_remap = "/tf_static:=" + test_namespace + "/tf_static";
        const char* args[] = {"test_driver_safety",
                              "--ros-args",
                              "-p",
                              "enable_diagnostics:=false",
                              "-p",
                              "cmd_vel_timeout:=0.2",
                              "-r",
                              namespace_remap.c_str(),
                              "-r",
                              tf_remap.c_str(),
                              "-r",
                              tf_static_remap.c_str()};
        rclcpp::init(static_cast<int>(sizeof(args) / sizeof(args[0])), args);
    }

    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override {
        dynamixel::motors = {};
        dynamixel::writes.clear();
        driver = std::make_shared<OdometryNode>();
        observer = std::make_shared<rclcpp::Node>("driver_test");
        command = observer->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
        odom = observer->create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr msg) { received.push_back(*msg); });
        tf = observer->create_subscription<tf2_msgs::msg::TFMessage>(
            "tf", 10, [this](tf2_msgs::msg::TFMessage::SharedPtr msg) { transforms += msg->transforms.size(); });
        executor.add_node(driver);
        executor.add_node(observer);
    }

    void TearDown() override {
        if (driver) {
            executor.remove_node(driver);
        }
        executor.remove_node(observer);
        driver.reset();
        observer.reset();
    }

    void spinFor(std::chrono::milliseconds duration) {
        const auto end = std::chrono::steady_clock::now() + duration;
        do {
            executor.spin_some();
            std::this_thread::sleep_for(5ms);
        } while (std::chrono::steady_clock::now() < end);
        executor.spin_some();
    }

    std::shared_ptr<OdometryNode> driver;
    rclcpp::Node::SharedPtr observer;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf;
    rclcpp::executors::SingleThreadedExecutor executor;
    std::vector<nav_msgs::msg::Odometry> received;
    size_t transforms = 0;
};

TEST_F(DriverSafety, OdometryTfCanBeDisabledWithoutStoppingOdometryOrMotorCommands) {
    spinFor(350ms);
    ASSERT_GT(transforms, 0u);
    ASSERT_FALSE(received.empty());
    ASSERT_TRUE(driver->set_parameter(rclcpp::Parameter("publish_odom_tf", false)).successful);
    spinFor(150ms);
    const auto tf_count = transforms;
    const auto odom_count = received.size();
    geometry_msgs::msg::Twist msg;
    msg.linear.x = 0.1;
    command->publish(msg);
    spinFor(250ms);
    EXPECT_EQ(transforms, tf_count);
    EXPECT_GT(received.size(), odom_count);
    ASSERT_GE(dynamixel::writes.size(), 2u);
    EXPECT_NE(dynamixel::writes[0].velocity, 0u);
    EXPECT_NE(dynamixel::writes[1].velocity, 0u);
    ASSERT_TRUE(driver->set_parameter(rclcpp::Parameter("publish_odom_tf", true)).successful);
    spinFor(250ms);
    EXPECT_GT(transforms, tf_count);
}

TEST_F(DriverSafety, StopsAfterCommandLossRetriesFailuresAndStopsOnShutdown) {
    spinFor(150ms);
    ASSERT_GT(command->get_subscription_count(), 0u);
    geometry_msgs::msg::Twist msg;
    msg.linear.x = 0.1;
    command->publish(msg);
    spinFor(80ms);
    ASSERT_GE(dynamixel::writes.size(), 2u);
    EXPECT_NE(dynamixel::writes[0].velocity, 0u);
    EXPECT_NE(dynamixel::writes[1].velocity, 0u);

    command->publish(msg);
    spinFor(120ms);
    ASSERT_EQ(dynamixel::writes.size(), 4u);

    dynamixel::motors[1].stop_failures = 1;
    spinFor(200ms);
    ASSERT_GE(dynamixel::writes.size(), 8u);
    EXPECT_EQ(dynamixel::writes[4].velocity, 0u);
    EXPECT_FALSE(dynamixel::writes[4].success);
    EXPECT_EQ(dynamixel::writes[5].velocity, 0u);
    EXPECT_TRUE(dynamixel::writes[5].success);
    EXPECT_EQ(dynamixel::writes[6].velocity, 0u);
    EXPECT_TRUE(dynamixel::writes[6].success);
    EXPECT_EQ(dynamixel::writes[7].velocity, 0u);
    EXPECT_TRUE(dynamixel::writes[7].success);
    const auto stopped_count = dynamixel::writes.size();
    spinFor(100ms);
    EXPECT_EQ(dynamixel::writes.size(), stopped_count);

    command->publish(msg);
    spinFor(50ms);
    ASSERT_EQ(dynamixel::writes.size(), stopped_count + 2);
    EXPECT_NE(dynamixel::writes[stopped_count].velocity, 0u);
    EXPECT_NE(dynamixel::writes[stopped_count + 1].velocity, 0u);
    executor.remove_node(driver);
    driver.reset();
    ASSERT_EQ(dynamixel::writes.size(), stopped_count + 4);
    EXPECT_EQ(dynamixel::writes[stopped_count + 2].velocity, 0u);
    EXPECT_EQ(dynamixel::writes[stopped_count + 3].velocity, 0u);
}

TEST_F(DriverSafety, FailedEncoderPairDoesNotPublishOrAdvanceEitherBaseline) {
    spinFor(250ms);
    ASSERT_FALSE(received.empty());
    dynamixel::motors[1].position = 100;
    dynamixel::motors[2].position = static_cast<uint32_t>(-100);
    spinFor(120ms);
    ASSERT_FALSE(received.empty());
    const auto before_failure = received.back();

    dynamixel::motors[1].position = 200;
    dynamixel::motors[2].position = static_cast<uint32_t>(-200);
    dynamixel::motors[2].read_failure = true;
    spinFor(250ms);
    const auto count = received.size();
    spinFor(150ms);
    EXPECT_EQ(received.size(), count);

    dynamixel::motors[2].read_failure = false;
    dynamixel::motors[1].read_packet_error = 1;
    spinFor(150ms);
    EXPECT_EQ(received.size(), count);

    dynamixel::motors[1].read_packet_error = 0;
    spinFor(110ms);
    ASSERT_GT(received.size(), count);
    const auto& recovered = received[count];
    const double expected_distance = 2.0 * M_PI * 0.033 * 100.0 / 4096.0;
    EXPECT_NEAR(recovered.pose.pose.position.x - before_failure.pose.pose.position.x, expected_distance, 1e-6);
    EXPECT_GT(recovered.twist.twist.linear.x, 0.0);
    EXPECT_LT(recovered.twist.twist.linear.x, expected_distance / 0.3);
}

TEST_F(DriverSafety, FirstValidEncoderPairEstablishesBaseline) {
    dynamixel::motors[1].position = 10000;
    dynamixel::motors[2].position = static_cast<uint32_t>(-8000);
    dynamixel::motors[2].read_failure = true;
    spinFor(150ms);
    EXPECT_TRUE(received.empty());

    dynamixel::motors[2].read_failure = false;
    spinFor(250ms);
    ASSERT_FALSE(received.empty());
    EXPECT_NEAR(received.back().pose.pose.position.x, 0.0, 1e-8);
    EXPECT_NEAR(received.back().pose.pose.orientation.z, 0.0, 1e-8);
    EXPECT_NEAR(received.back().twist.twist.linear.x, 0.0, 1e-8);
    EXPECT_NEAR(received.back().twist.twist.angular.z, 0.0, 1e-8);
}

TEST_F(DriverSafety, MultiTurnDisplacementAcrossSignedBoundarySurvivesReadFailure) {
    dynamixel::motors[1].position = 0x7ffffff0u;
    dynamixel::motors[2].position = 0x80000010u;
    spinFor(250ms);
    ASSERT_FALSE(received.empty());
    const double initial_x = received.back().pose.pose.position.x;

    dynamixel::motors[2].read_failure = true;
    dynamixel::motors[1].position += 3000u;
    dynamixel::motors[2].position -= 3000u;
    spinFor(150ms);
    const auto count = received.size();
    dynamixel::motors[2].read_failure = false;
    spinFor(150ms);
    ASSERT_GT(received.size(), count);
    const double distance = 2.0 * M_PI * 0.033 * 3000.0 / 4096.0;
    EXPECT_NEAR(received.back().pose.pose.position.x - initial_x, distance, 1e-6);

    dynamixel::motors[1].position -= 6000u;
    dynamixel::motors[2].position += 6000u;
    spinFor(150ms);
    EXPECT_NEAR(received.back().pose.pose.position.x - initial_x, -distance, 1e-6);
}
