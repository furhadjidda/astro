"""Focused tests for the timestamp capture and plot tool."""

import csv
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools import ros_timestamp_monitor as monitor


def write_samples(path, topics):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(monitor.CSV_FIELDS)
        for index, topic in enumerate(topics):
            writer.writerow((index, topic, "frame", 1_000_000_000, 2_000_000_000, 1))


class TimestampMonitorTest(unittest.TestCase):
    def test_detects_large_jump_and_small_backward_step(self):
        samples = [
            monitor.Sample(0.0, 10_000_000_000, 0.1),
            monitor.Sample(0.1, 10_100_000_000, 0.1),
            monitor.Sample(0.2, 4_305_200_000_000, -4295.0),
            monitor.Sample(0.3, 4_305_050_000_000, -4294.7),
        ]
        jumps, backwards = monitor.timestamp_events(samples)
        self.assertEqual(jumps, [samples[2]])
        self.assertEqual(backwards, [samples[3]])

    def test_topic_names_and_legacy_compressed_csv(self):
        compressed = monitor.topic_names("robot2", "compressed")
        raw = monitor.topic_names("robot2", "raw")
        self.assertEqual(
            compressed["depth"],
            "/robot2/camera/camera/aligned_depth_to_color/image_raw/compressedDepth",
        )
        self.assertEqual(raw["rgb"], "/robot2/camera/camera/color/image_raw")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "samples.csv"
            write_samples(path, ("rgb_compressed", "depth_compressed"))
            samples = monitor.load_samples(path)
            self.assertEqual(len(samples["rgb"]), 1)
            self.assertEqual(len(samples["depth"]), 1)

    def test_partial_capture_is_plotted_and_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "samples.csv"
            output = Path(directory) / "plot.png"
            write_samples(path, ("rgb", "camera_info"))
            self.assertEqual(monitor.plot_csv(path, output), ["depth", "odom"])
            self.assertTrue(output.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))
            with self.assertRaises(FileExistsError):
                monitor.plot_csv(path, output)

    def test_remote_capture_uses_configured_arguments_and_preserves_csv(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)

            def fake_run(command, **kwargs):
                self.assertEqual(
                    command[:5],
                    ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"],
                )
                self.assertEqual(command[5], "astro@robot")
                self.assertIn("robot2", command[6])
                self.assertIn("custom-container", command[6])
                self.assertIn("--transport raw", command[6])
                self.assertIn(b"def capture(", kwargs["input"])
                self.assertEqual(kwargs["timeout"], 65.0)
                kwargs["stdout"].write(b"recorded data\n")
                return subprocess.CompletedProcess(command, 0)

            with patch.object(
                monitor.subprocess, "run", side_effect=fake_run
            ), patch.object(monitor, "plot_csv", return_value=[]) as plot:
                self.assertEqual(
                    monitor.record(
                        "astro@robot", "custom-container", "robot2", 5.0, "raw", output
                    ),
                    [],
                )
            csv_path, png_path = plot.call_args.args
            self.assertEqual(csv_path.read_bytes(), b"recorded data\n")
            self.assertEqual(png_path, csv_path.with_suffix(".png"))

    def test_capture_failure_reports_retained_partial_csv(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(
            monitor.subprocess,
            "run",
            return_value=subprocess.CompletedProcess("ssh", 1),
        ):
            with self.assertRaisesRegex(RuntimeError, "incomplete CSV retained"):
                monitor.record(
                    "astro@robot",
                    "astro-ros-1",
                    "robot2",
                    1.0,
                    "compressed",
                    Path(directory),
                )
            self.assertEqual(len(list(Path(directory).glob("*.csv"))), 1)

    def test_partial_remote_capture_is_plotted(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)

            def fake_run(command, **kwargs):
                kwargs["stdout"].write(b"partial data\n")
                return subprocess.CompletedProcess(
                    command, monitor.MISSING_STREAMS_EXIT
                )

            with patch.object(
                monitor.subprocess, "run", side_effect=fake_run
            ), patch.object(monitor, "plot_csv", return_value=["depth"]):
                missing = monitor.record(
                    "astro@robot", "astro-ros-1", "robot2", 1.0, "compressed", output
                )
            self.assertEqual(missing, ["depth"])

    def test_direct_capture_fails_when_a_stream_is_missing(self):
        with patch.object(
            sys, "argv", ["monitor", "capture", "--namespace", "robot2"]
        ), patch.object(monitor, "capture", return_value=["depth"]):
            self.assertEqual(monitor.main(), monitor.MISSING_STREAMS_EXIT)


if __name__ == "__main__":
    unittest.main()
