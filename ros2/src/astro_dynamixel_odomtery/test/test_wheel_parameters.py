import os
import subprocess

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.node import Node


@pytest.mark.parametrize(
    "model,separation",
    [("burger", 0.160), ("waffle", 0.287), ("waffle_pi", 0.287)],
)
@pytest.mark.parametrize("node_name", ["odometry_node", "astro_ros_odometry"])
def test_model_file_applies_to_node(model, separation, node_name):
    parameter_file = os.path.join(
        get_package_share_directory("astro_dynamixel_odometry"),
        "param",
        f"{model}.yaml",
    )
    rclpy.init(args=["--ros-args", "--params-file", parameter_file])
    try:
        node = Node(node_name)
        try:
            assert node.declare_parameter("wheels.separation", 1.0).value == separation
            assert node.declare_parameter("wheels.radius", 1.0).value == 0.033
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("parameter", ["wheels.separation", "wheels.radius"])
@pytest.mark.parametrize("value", ["0.0", "-1.0", ".nan", ".inf"])
def test_invalid_geometry_is_rejected_before_hardware_access(parameter, value):
    executable = os.path.join(
        get_package_prefix("astro_dynamixel_odometry"),
        "lib",
        "astro_dynamixel_odometry",
        "astro_ros_odometry",
    )
    result = subprocess.run(
        [executable, "--ros-args", "-p", f"{parameter}:={value}"],
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode != 0
    assert "Wheel separation and radius must be finite and positive" in result.stderr
    assert "Failed to open the port" not in result.stderr


@pytest.mark.parametrize(
    "parameter", ["diagnostics.temperature_warn_c", "diagnostics.load_warn_percent"]
)
def test_invalid_motor_warning_is_rejected_before_hardware_access(parameter):
    executable = os.path.join(
        get_package_prefix("astro_dynamixel_odometry"),
        "lib",
        "astro_dynamixel_odometry",
        "astro_ros_odometry",
    )
    result = subprocess.run(
        [executable, "--ros-args", "-p", f"{parameter}:=-2.0"],
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode != 0
    assert "Motor warning thresholds must be non-negative or -1" in result.stderr
    assert "Failed to open the port" not in result.stderr


@pytest.mark.parametrize("value", ["0.0", "-1.0", ".nan", ".inf"])
def test_invalid_command_timeout_is_rejected_before_hardware_access(value):
    executable = os.path.join(
        get_package_prefix("astro_dynamixel_odometry"),
        "lib",
        "astro_dynamixel_odometry",
        "astro_ros_odometry",
    )
    result = subprocess.run(
        [executable, "--ros-args", "-p", f"cmd_vel_timeout:={value}"],
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode != 0
    assert "cmd_vel_timeout must be finite and positive" in result.stderr
    assert "Failed to open the port" not in result.stderr
