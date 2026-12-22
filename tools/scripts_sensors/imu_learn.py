#!/usr/bin/env python3
"""Summarize a stationary IMU recording from a live ROS 2 topic.

Usage: python3 imu_still.py /your/imu_topic [seconds]
"""

import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def summarize(accel: np.ndarray, gyro: np.ndarray) -> str:
    """accel (m/s^2) and gyro (rad/s) are Nx3 arrays in the sensor frame."""
    ax, ay, az = accel.mean(axis=0)
    roll = np.degrees(np.arctan2(ay, az))
    pitch = np.degrees(np.arctan2(-ax, np.hypot(ay, az)))
    return "\n".join(
        [
            f"samples     : {len(accel)}",
            f"accel mean  : {np.round(accel.mean(axis=0), 3)}",
            f"accel std   : {np.round(accel.std(axis=0), 3)}",
            f"magnitude   : {np.linalg.norm([ax, ay, az]):.3f} (expect about 9.81)",
            f"roll, pitch : {roll:.2f}, {pitch:.2f} deg",
            f"gyro bias   : {np.round(gyro.mean(axis=0), 5)} rad/s",
        ]
    )


def main() -> None:
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    topic = sys.argv[1]
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0

    rclpy.init()
    node = rclpy.create_node("imu_still_test")
    accel, gyro, frames = [], [], set()

    def on_imu(msg: Imu) -> None:
        a, w = msg.linear_acceleration, msg.angular_velocity
        accel.append((a.x, a.y, a.z))
        gyro.append((w.x, w.y, w.z))
        frames.add(msg.header.frame_id)

    node.create_subscription(Imu, topic, on_imu, qos_profile_sensor_data)

    end = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    if accel:
        print(f"frame_id    : {', '.join(frames)}")
        print(summarize(np.array(accel), np.array(gyro)))
    else:
        print(f"No messages on {topic}. Check the name with: ros2 topic list")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
