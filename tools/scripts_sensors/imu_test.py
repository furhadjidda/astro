#!/usr/bin/env python3
"""Record a ROS 2 IMU topic, print statistics and plot the samples.

Usage: python3 imu_learn.py /your/imu_topic [seconds]
"""

import sys
import time

import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

BIAS_SECONDS = 3.0  # keep the robot still this long at the start
SPIKE_LIMIT = np.array([2.0] * 3 + [1.0] * 3)  # accel m/s^2, gyro rad/s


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
            f"accel p2p   : {np.round(np.ptp(accel, axis=0), 2)}",
            f"magnitude   : {np.linalg.norm([ax, ay, az]):.3f} (expect about 9.81)",
            f"roll, pitch : {roll:.2f}, {pitch:.2f} deg",
            f"gyro mean   : {np.round(gyro.mean(axis=0), 5)} rad/s",
            f"gyro std    : {np.round(gyro.std(axis=0), 4)}",
        ]
    )


def find_spikes(accel: np.ndarray, gyro: np.ndarray) -> np.ndarray:
    """Indices of samples far from the median on any axis."""
    data = np.hstack([accel, gyro])
    bad = np.abs(data - np.median(data, axis=0)) > SPIKE_LIMIT
    return np.flatnonzero(bad.any(axis=1))


def turn_angle(t: np.ndarray, gz: np.ndarray) -> float:
    """Integrated z rotation (rad), using the first seconds as the bias."""
    rate = gz - gz[t <= BIAS_SECONDS].mean()
    return float(np.sum(0.5 * (rate[1:] + rate[:-1]) * np.diff(t)))


def plot(
    t: np.ndarray, accel: np.ndarray, gyro: np.ndarray, spikes: np.ndarray, title: str
) -> None:
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(14, 8))
    panels = [(accel, "accel (m/s^2)"), (gyro, "gyro (rad/s)")]
    for axis, (data, label) in zip(axes, panels):
        for i, name in enumerate("xyz"):
            axis.plot(t, data[:, i], ".-", markersize=3, linewidth=0.8, label=name)
        for s in spikes:
            axis.axvline(t[s], color="red", alpha=0.2)
        axis.set_ylabel(label)
        axis.legend(loc="upper right")
        axis.grid(True)
    axes[0].set_title(title)
    axes[1].set_xlabel("seconds since first sample (receive time)")
    fig.tight_layout()
    fig.savefig("imu_plot.png", dpi=150)
    plt.show()


def main() -> None:
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    topic = sys.argv[1]
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0

    rclpy.init()
    node = rclpy.create_node("imu_learn")
    stamps, accel, gyro, frames = [], [], [], set()

    def on_imu(msg: Imu) -> None:
        a, w = msg.linear_acceleration, msg.angular_velocity
        stamps.append(time.time())
        accel.append((a.x, a.y, a.z))
        gyro.append((w.x, w.y, w.z))
        frames.add(msg.header.frame_id)

    node.create_subscription(Imu, topic, on_imu, qos_profile_sensor_data)

    end = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    rclpy.shutdown()

    if len(stamps) < 2:
        sys.exit(f"Not enough messages on {topic}. Check: ros2 topic list")

    t = np.array(stamps) - stamps[0]
    a, g = np.array(accel), np.array(gyro)
    spikes = find_spikes(a, g)
    angle = turn_angle(t, g[:, 2])

    print(f"frame_id    : {', '.join(frames)}")
    print(f"start time  : {stamps[0]:.3f} (Unix seconds)")
    print(summarize(a, g))
    print(f"largest gap : {np.diff(t).max():.3f} s")
    print(f"z turn      : {angle:.3f} rad ({np.degrees(angle):.1f} deg)")
    print(f"spikes      : {len(spikes)}")
    for i in spikes:
        print(f"  t={t[i]:.2f} s  {np.round(np.hstack([a[i], g[i]]), 3)}")

    plot(t, a, g, spikes, topic)


if __name__ == "__main__":
    main()
