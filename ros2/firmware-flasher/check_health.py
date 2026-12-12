#!/usr/bin/env python3
"""Wait for the expected firmware identity over micro-ROS."""

import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


def main() -> int:
    expected = sys.argv[1]
    rclpy.init()
    node = Node("astro_firmware_deploy_check")
    matched = False

    def received(message: String) -> None:
        nonlocal matched
        if message.data == expected:
            matched = True

    subscription = node.create_subscription(
        String, "/astro/firmware_build_id", received, 10
    )
    deadline = time.monotonic() + 180
    try:
        while not matched and time.monotonic() < deadline:
            rclpy.spin_once(
                node, timeout_sec=min(1.0, max(0.0, deadline - time.monotonic()))
            )
        if not matched:
            print(
                f"Timed out waiting for firmware build ID {expected}", file=sys.stderr
            )
            return 1
        return 0
    except (ExternalShutdownException, KeyboardInterrupt):
        print("Firmware build ID check interrupted before a match", file=sys.stderr)
        return 1
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
