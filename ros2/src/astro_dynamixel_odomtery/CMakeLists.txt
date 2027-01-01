################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
project(astro_dynamixel_odometry)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(dynamixel_sdk REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcutils REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(turtlebot3_msgs REQUIRED)

################################################################################
# Build
################################################################################

set(DEPENDENCIES
  "dynamixel_sdk"
  "diagnostic_msgs"
  "geometry_msgs"
  "message_filters"
  "nav_msgs"
  "rcl_interfaces"
  "rclcpp"
  "rcutils"
  "sensor_msgs"
  "std_msgs"
  "std_srvs"
  "tf2"
  "tf2_ros"
  "turtlebot3_msgs"
)

set(EXECUTABLE_NAME "astro_ros_odometry")

add_executable(${EXECUTABLE_NAME} src/node_main.cpp)
ament_target_dependencies(${EXECUTABLE_NAME} ${DEPENDENCIES})

################################################################################
# Install
################################################################################
install(DIRECTORY param
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS ${EXECUTABLE_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tf2_msgs REQUIRED)
  ament_add_pytest_test(wheel_parameters test/test_wheel_parameters.py)
  ament_add_gtest(motor_telemetry test/test_motor_telemetry.cpp)
  ament_add_gtest(driver_safety test/test_driver_safety.cpp)
  target_include_directories(driver_safety BEFORE PRIVATE test/fake_sdk)
  set(TEST_DEPENDENCIES ${DEPENDENCIES})
  list(REMOVE_ITEM TEST_DEPENDENCIES dynamixel_sdk)
  ament_target_dependencies(driver_safety ${TEST_DEPENDENCIES} tf2_msgs)
endif()

################################################################################
# Macro for ament package
################################################################################
ament_export_include_directories(include)
ament_package()
