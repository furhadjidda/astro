"""Collect a short snapshot of diagnostics inside the robot's ROS container."""

import json
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main(stream=False):
    rclpy.init()
    node = Node("astro_web_diagnostics_reader")
    statuses = {}

    def receive(message):
        for status in message.status:
            statuses[(status.name, status.hardware_id)] = {
                "name": status.name,
                "hardware_id": status.hardware_id,
                "level": status.level[0]
                if isinstance(status.level, bytes)
                else status.level,
                "message": status.message,
                "values": [
                    {"key": item.key, "value": item.value} for item in status.values
                ],
            }
            if stream:
                print(
                    json.dumps(statuses[(status.name, status.hardware_id)]), flush=True
                )

    node.create_subscription(
        DiagnosticArray, "/diagnostics", receive, qos_profile_sensor_data
    )
    try:
        if stream:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        else:
            deadline = time.monotonic() + 5.0
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            print(json.dumps(list(statuses.values())), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main("--stream" in sys.argv[1:])
