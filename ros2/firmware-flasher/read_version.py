#!/usr/bin/env python3
"""Read a fresh firmware version from the robot's micro-ROS topic."""

import json
import os
import re
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main() -> None:
    namespace = os.environ.get("ASTRO_ROBOT_NAMESPACE", "robot1")
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", namespace):
        raise ValueError("Invalid ASTRO_ROBOT_NAMESPACE")

    rclpy.init()
    node = Node("astro_firmware_version_query")
    version = None

    def received(message: String) -> None:
        nonlocal version
        version = message.data

    topic = f"/{namespace}/astro/firmware_version"
    subscription = node.create_subscription(String, topic, received, 10)
    try:
        deadline = time.monotonic() + 6
        while version is None and time.monotonic() < deadline:
            rclpy.spin_once(
                node, timeout_sec=min(1.0, max(0.0, deadline - time.monotonic()))
            )
        if version is None:
            print(
                json.dumps(
                    {
                        "version": None,
                        "detail": f"No firmware version received on {topic}",
                    }
                )
            )
        elif node.count_publishers(topic) > 1:
            print(
                json.dumps(
                    {
                        "version": None,
                        "detail": f"Multiple firmware publishers on {topic}",
                    }
                )
            )
        else:
            print(json.dumps({"version": version, "detail": None}))
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
