"""Focused tests for the workstation ROS timestamp monitor."""

import argparse
import datetime
import tempfile
import unittest
from pathlib import Path

from tools import ros_timestamp_monitor as monitor


class TimestampMonitorTest(unittest.TestCase):
    def test_selects_robot_specific_topics_for_compressed_transport(self):
        waffle = monitor.topic_names("waffle", "robot1", "compressed")
        burger = monitor.topic_names("burger", "robot_burger_1", "compressed")

        self.assertEqual(
            waffle,
            {
                "rgb": "/robot1/camera/camera/color/image_raw/compressed",
                "depth": (
                    "/robot1/camera/camera/aligned_depth_to_color/image_raw/"
                    "compressedDepth"
                ),
                "camera_info": "/robot1/camera/camera/color/camera_info",
                "odom": "/robot1/odom",
            },
        )
        self.assertEqual(
            burger,
            {
                "rgb": "/robot_burger_1/oak/rgb/image_raw/compressed",
                "depth": "/robot_burger_1/oak/stereo/image_raw/compressedDepth",
                "camera_info": "/robot_burger_1/oak/rgb/camera_info",
                "odom": "/robot_burger_1/odom",
            },
        )

    def test_selects_raw_image_topics(self):
        self.assertEqual(
            monitor.topic_names("burger", "robot1", "raw"),
            {
                "rgb": "/robot1/oak/rgb/image_raw",
                "depth": "/robot1/oak/stereo/image_raw",
                "camera_info": "/robot1/oak/rgb/camera_info",
                "odom": "/robot1/odom",
            },
        )

    def test_age_statistics_reports_mean_and_sample_standard_deviation(self):
        samples = [monitor.Sample(0.0, 0.1), monitor.Sample(0.1, 0.3)]
        mean_age, stddev = monitor.age_statistics(samples)
        self.assertAlmostEqual(mean_age, 0.2)
        self.assertAlmostEqual(stddev, 0.141421356)

    def test_age_statistics_handles_one_or_zero_samples(self):
        self.assertEqual(monitor.age_statistics([]), (None, None))
        mean_age, stddev = monitor.age_statistics([monitor.Sample(0.0, 0.1)])
        self.assertEqual(mean_age, 0.1)
        self.assertIsNone(stddev)

    def test_parser_requires_robot_and_namespace(self):
        args = monitor.build_parser().parse_args(
            ["--robot", "waffle", "--namespace", "/robot1/"]
        )
        self.assertEqual(args.robot, "waffle")
        self.assertEqual(args.namespace, "robot1")
        self.assertEqual(args.duration, 90.0)
        self.assertEqual(args.transport, "compressed")

    def test_namespace_rejects_invalid_ros_names(self):
        with self.assertRaises(argparse.ArgumentTypeError):
            monitor.namespace_value("bad namespace")

    def test_plot_marks_all_streams_when_no_topics_are_received(self):
        samples = {name: [] for name, _, _ in monitor.STREAMS}
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "empty-capture.png"
            missing = monitor.create_plot(
                samples, output, datetime.datetime.now(datetime.timezone.utc)
            )
            self.assertEqual(missing, list(samples))
            self.assertTrue(output.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))

    def test_plot_renders_received_message_age(self):
        samples = {name: [] for name, _, _ in monitor.STREAMS}
        samples["rgb"].append(monitor.Sample(0.25, 0.08))
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "capture.png"
            missing = monitor.create_plot(
                samples, output, datetime.datetime.now(datetime.timezone.utc)
            )
            self.assertEqual(missing, ["depth", "camera_info", "odom"])
            self.assertTrue(output.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))


if __name__ == "__main__":
    unittest.main()
