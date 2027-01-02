#!/usr/bin/env python3
"""Monitor a robot's ROS timestamps from the workstation and plot their age.

Run this in a sourced ROS 2 Jazzy environment that can discover the robot:

  python3 tools/ros_timestamp_monitor.py --robot waffle --namespace robot1
  python3 tools/ros_timestamp_monitor.py --robot burger --namespace robot_burger_1

Each run saves a CSV and PNG under timestamp_reports/ by default.
"""

import argparse
import csv
import datetime
import math
import re
import statistics
import sys
import time
from pathlib import Path
from typing import NamedTuple

STREAMS = (
    ("rgb", "RGB", "#0072B2"),
    ("depth", "Depth", "#009E73"),
    ("camera_info", "Camera info", "#CC79A7"),
    ("odom", "Odometry", "#E69F00"),
)
CSV_FIELDS = ("elapsed_s", "topic", "frame_id", "stamp_ns", "received_unix_ns", "age_s")
ROBOT_TOPIC_LAYOUTS = {
    "waffle": {
        "rgb": "camera/camera/color/image_raw",
        "depth": "camera/camera/aligned_depth_to_color/image_raw",
        "camera_info": "camera/camera/color/camera_info",
    },
    "burger": {
        "rgb": "oak/rgb/image_raw",
        "depth": "oak/stereo/image_raw",
        "camera_info": "oak/rgb/camera_info",
    },
}


class Sample(NamedTuple):
    """One received message's elapsed time and measured timestamp age."""

    elapsed: float
    age: float


def positive_seconds(value):
    """Parse a positive, finite capture duration."""
    try:
        seconds = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("duration must be a number") from exc
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("duration must be a positive finite number")
    return seconds


def namespace_value(value):
    """Validate a ROS namespace, allowing surrounding slashes."""
    namespace = value.strip("/")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*", namespace):
        raise argparse.ArgumentTypeError(
            "namespace must contain valid ROS name segments"
        )
    return namespace


def topic_names(robot, namespace, transport):
    """Return the monitored topic names for a robot's camera and transport."""
    try:
        layout = ROBOT_TOPIC_LAYOUTS[robot]
    except KeyError as exc:
        raise ValueError(f"unsupported robot {robot!r}") from exc

    prefix = f"/{namespace}"
    topics = {name: f"{prefix}/{path}" for name, path in layout.items()}
    if transport == "compressed":
        topics["rgb"] += "/compressed"
        topics["depth"] += "/compressedDepth"
    topics["odom"] = f"{prefix}/odom"
    return topics


def age_statistics(samples):
    """Return mean age and sample standard deviation, or None for empty data."""
    ages = [sample.age for sample in samples]
    if not ages:
        return None, None
    mean_age = statistics.mean(ages)
    sample_stddev = statistics.stdev(ages) if len(ages) > 1 else None
    return mean_age, sample_stddev


def create_plot(samples_by_stream, output_path, start_utc):
    """Plot each stream's age and save a PNG; return streams with no messages."""
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.ticker import MaxNLocator
    except ImportError as exc:
        raise RuntimeError(
            "Matplotlib is required; install python3-matplotlib in the workstation "
            "ROS environment"
        ) from exc

    if output_path.exists():
        raise FileExistsError(f"plot already exists: {output_path}")

    fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
    missing = []
    try:
        for ax, (name, label, color) in zip(axes, STREAMS):
            samples = samples_by_stream[name]
            ax.set_ylabel(f"{label}\nage (s)")
            ax.grid(alpha=0.25)
            ax.yaxis.set_major_locator(MaxNLocator(4))
            if not samples:
                missing.append(name)
                ax.text(
                    0.5,
                    0.5,
                    "NO MESSAGES RECEIVED",
                    transform=ax.transAxes,
                    ha="center",
                )
                continue

            ax.scatter(
                [sample.elapsed for sample in samples],
                [sample.age for sample in samples],
                s=8,
                color=color,
                alpha=0.8,
            )
            ax.axhline(0, color="gray", linewidth=0.8, linestyle="--")
            mean_age, stddev = age_statistics(samples)
            if mean_age is None:
                stats_text = "mean/average: n/a | sample SD: n/a"
            else:
                stddev_text = f"{stddev:.4f} s" if stddev is not None else "n/a (n < 2)"
                stats_text = (
                    f"mean/average: {mean_age:.4f} s | sample SD: {stddev_text}"
                )
            ax.text(
                0.99,
                0.90,
                f"{len(samples)} samples\n{stats_text}",
                transform=ax.transAxes,
                ha="right",
                va="top",
                fontsize=9,
                bbox={"facecolor": "white", "alpha": 0.8, "edgecolor": "none"},
            )

        fig.suptitle(
            "ROS message timestamp age measured on the workstation", fontsize=15
        )
        fig.text(
            0.5,
            0.945,
            f"Start {start_utc:%Y-%m-%d %H:%M:%S} UTC | "
            "age = workstation callback time - message header.stamp",
            ha="center",
            va="top",
            fontsize=10,
        )
        axes[-1].set_xlabel("Elapsed time since monitoring started (seconds)")
        fig.tight_layout(rect=(0.02, 0.02, 0.99, 0.91))
        fig.savefig(output_path, dpi=160)
    finally:
        plt.close(fig)
    return missing


def monitor(robot, namespace, duration, transport, output_dir):
    """Subscribe from the workstation, save samples, and generate their plot."""
    try:
        import matplotlib
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    except ImportError as exc:
        raise RuntimeError(
            "ROS Jazzy Python packages and Matplotlib are required; source ROS "
            "and install python3-matplotlib in the workstation environment"
        ) from exc

    matplotlib.use("Agg")
    topics = topic_names(robot, namespace, transport)
    image_type = CompressedImage if transport == "compressed" else Image
    message_types = {
        "rgb": image_type,
        "depth": image_type,
        "camera_info": CameraInfo,
        "odom": Odometry,
    }

    output_dir.mkdir(parents=True, exist_ok=True)
    start_utc = datetime.datetime.now(datetime.timezone.utc)
    filename = (
        f"timestamps_{robot}_{namespace.replace('/', '_')}_"
        f"{start_utc:%Y%m%dT%H%M%S_%fZ}"
    )
    csv_path = output_dir / f"{filename}.csv"
    plot_path = output_dir / f"{filename}.png"
    samples = {name: [] for name, _, _ in STREAMS}

    rclpy.init()
    node = Node("astro_timestamp_monitor")
    start_monotonic_ns = time.monotonic_ns()
    subscriptions = []
    try:
        with csv_path.open("x", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(CSV_FIELDS)

            def callback_for(name):
                def callback(message):
                    received_ns = time.time_ns()
                    elapsed = (time.monotonic_ns() - start_monotonic_ns) / 1e9
                    stamp_ns = (
                        message.header.stamp.sec * 1_000_000_000
                        + message.header.stamp.nanosec
                    )
                    age = (received_ns - stamp_ns) / 1e9
                    samples[name].append(Sample(elapsed, age))
                    writer.writerow(
                        (
                            f"{elapsed:.9f}",
                            name,
                            message.header.frame_id,
                            stamp_ns,
                            received_ns,
                            f"{age:.9f}",
                        )
                    )

                return callback

            for name, topic in topics.items():
                subscriptions.append(
                    node.create_subscription(
                        message_types[name],
                        topic,
                        callback_for(name),
                        qos_profile_sensor_data,
                    )
                )

            print(
                f"Monitoring {robot} ({namespace}) for {duration:g} seconds:",
                flush=True,
            )
            for name, topic in topics.items():
                print(f"  {name}: {topic}", flush=True)
            while (time.monotonic_ns() - start_monotonic_ns) / 1e9 < duration:
                rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    for name, label, _ in STREAMS:
        count = len(samples[name])
        mean_age, stddev = age_statistics(samples[name])
        if mean_age is None:
            print(f"{label}: no messages; mean/average: n/a; sample SD: n/a")
        elif stddev is None:
            print(
                f"{label}: {count} messages; mean/average: {mean_age:.6f} s; "
                "sample SD: n/a (fewer than 2 samples)"
            )
        else:
            print(
                f"{label}: {count} messages; mean/average: {mean_age:.6f} s; "
                f"sample SD: {stddev:.6f} s"
            )
    missing_streams = create_plot(samples, plot_path, start_utc)
    print(f"CSV: {csv_path}\nPlot: {plot_path}")
    return missing_streams


def build_parser():
    """Build the single-command workstation interface."""
    parser = argparse.ArgumentParser(
        description=(
            "Subscribe to a robot's ROS topics from the workstation, measure "
            "message timestamp age, and save a CSV and PNG plot."
        ),
        epilog=(
            "Run in a sourced ROS 2 Jazzy environment configured to discover "
            "the robot (including its ROS_DOMAIN_ID and DDS network settings)."
        ),
    )
    parser.add_argument(
        "--robot",
        choices=tuple(ROBOT_TOPIC_LAYOUTS),
        required=True,
        help="waffle uses RealSense D455 topics; burger uses OAK-D topics",
    )
    parser.add_argument(
        "--namespace",
        type=namespace_value,
        required=True,
        help="robot ROS namespace, for example robot1 or robot_burger_1",
    )
    parser.add_argument(
        "--duration",
        type=positive_seconds,
        default=90.0,
        help="monitoring duration in seconds (default: 90)",
    )
    parser.add_argument(
        "--transport",
        choices=("raw", "compressed"),
        default="compressed",
        help="image transport to subscribe to (default: compressed)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("timestamp_reports"),
        help="directory for the CSV and PNG (default: timestamp_reports)",
    )
    return parser


def main(argv=None):
    """Parse options, monitor the selected robot, and report missing topics."""
    args = build_parser().parse_args(argv)
    try:
        missing = monitor(
            args.robot,
            args.namespace,
            args.duration,
            args.transport,
            args.output_dir,
        )
        if missing:
            print(f"No messages received for: {', '.join(missing)}", file=sys.stderr)
            return 1
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
