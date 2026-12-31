#!/usr/bin/env python3
"""Record robot ROS timestamps over SSH and plot their age on the robot."""

import argparse
import csv
import datetime
import math
import re
import shlex
import subprocess
import sys
import time
from pathlib import Path
from typing import NamedTuple

STREAMS = (
    ("rgb", "RGB", "#0072B2"),
    ("depth", "Aligned depth", "#009E73"),
    ("camera_info", "Camera info", "#CC79A7"),
    ("odom", "Odometry", "#E69F00"),
)
CSV_FIELDS = ("elapsed_s", "topic", "frame_id", "stamp_ns", "received_unix_ns", "age_s")
MISSING_STREAMS_EXIT = 3


class Sample(NamedTuple):
    elapsed: float
    stamp_ns: int
    age: float


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("duration must be a positive finite number")
    return seconds


def namespace_value(value):
    value = value.strip("/")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*", value):
        raise argparse.ArgumentTypeError(
            "namespace must contain valid ROS name segments"
        )
    return value


def topic_names(namespace, transport):
    camera = f"/{namespace}/camera/camera"
    rgb = f"{camera}/color/image_raw"
    depth = f"{camera}/aligned_depth_to_color/image_raw"
    if transport == "compressed":
        rgb += "/compressed"
        depth += "/compressedDepth"
    return {
        "rgb": rgb,
        "depth": depth,
        "camera_info": f"{camera}/color/camera_info",
        "odom": f"/{namespace}/odom",
    }


def capture(namespace, duration, transport):
    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    except ImportError as exc:
        raise RuntimeError(
            "ROS Jazzy Python packages are required for capture; source its setup.bash"
        ) from exc

    image_type = CompressedImage if transport == "compressed" else Image
    types = {
        "rgb": image_type,
        "depth": image_type,
        "camera_info": CameraInfo,
        "odom": Odometry,
    }
    rclpy.init()
    node = Node("astro_timestamp_monitor")
    start = time.monotonic_ns()
    writer = csv.writer(sys.stdout)
    writer.writerow(CSV_FIELDS)
    counts = dict.fromkeys(types, 0)

    def callback_for(name):
        def callback(message):
            now = time.time_ns()
            elapsed = (time.monotonic_ns() - start) / 1e9
            stamp = (
                message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            )
            writer.writerow(
                (
                    f"{elapsed:.9f}",
                    name,
                    message.header.frame_id,
                    stamp,
                    now,
                    f"{(now - stamp) / 1e9:.9f}",
                )
            )
            counts[name] += 1

        return callback

    subscriptions = []
    try:
        for name, topic in topic_names(namespace, transport).items():
            subscriptions.append(
                node.create_subscription(
                    types[name], topic, callback_for(name), qos_profile_sensor_data
                )
            )
        while (time.monotonic_ns() - start) / 1e9 < duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f"Received samples: {counts}", file=sys.stderr)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return [name for name, count in counts.items() if not count]


def load_samples(path):
    streams = {name: [] for name, _, _ in STREAMS}
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(CSV_FIELDS):
            raise ValueError(f"{path}: unexpected CSV columns")
        for line, row in enumerate(reader, 2):
            topic = {"rgb_compressed": "rgb", "depth_compressed": "depth"}.get(
                row["topic"], row["topic"]
            )
            if topic not in streams:
                raise ValueError(f"{path}:{line}: unknown topic {row['topic']!r}")
            try:
                sample = Sample(
                    float(row["elapsed_s"]), int(row["stamp_ns"]), float(row["age_s"])
                )
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{path}:{line}: invalid timestamp data") from exc
            if not math.isfinite(sample.elapsed) or not math.isfinite(sample.age):
                raise ValueError(f"{path}:{line}: non-finite timestamp data")
            streams[topic].append(sample)
    return streams


def timestamp_events(samples):
    jumps = []
    backwards = []
    for previous, current in zip(samples, samples[1:]):
        stamp_step = (current.stamp_ns - previous.stamp_ns) / 1e9
        if abs(stamp_step - (current.elapsed - previous.elapsed)) > 1:
            jumps.append(current)
        if stamp_step < 0:
            backwards.append(current)
    return jumps, backwards


def plot_csv(csv_path, output_path):
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.ticker import MaxNLocator
    except ImportError as exc:
        raise RuntimeError(
            "Matplotlib is required on the workstation; install python3-matplotlib"
        ) from exc

    streams = load_samples(csv_path)
    if not any(streams.values()):
        raise ValueError(f"{csv_path}: no samples received")
    if output_path.exists():
        raise FileExistsError(f"plot already exists: {output_path}")

    with csv_path.open(newline="") as stream:
        first_row = next(csv.DictReader(stream))
    start = int(first_row["received_unix_ns"]) / 1e9 - float(first_row["elapsed_s"])
    start_utc = datetime.datetime.fromtimestamp(start, datetime.timezone.utc)
    fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
    missing = []
    try:
        for ax, (name, label, color) in zip(axes, STREAMS):
            samples = streams[name]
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
            jumps, backwards = timestamp_events(samples)
            ages = [sample.age for sample in samples]
            ax.scatter(
                [sample.elapsed for sample in samples],
                ages,
                s=8,
                color=color,
                alpha=0.8,
            )
            ax.axhline(0, color="gray", linewidth=0.8, linestyle="--")
            for events, marker, marker_color in (
                (jumps, "x", "red"),
                (backwards, "v", "black"),
            ):
                if events:
                    ax.scatter(
                        [event.elapsed for event in events],
                        [event.age for event in events],
                        color=marker_color,
                        marker=marker,
                        s=48,
                        zorder=5,
                    )
            ax.text(
                0.99,
                0.90,
                f"{len(samples)} samples | {len(jumps)} jumps > 1 s | {len(backwards)} backward",
                transform=ax.transAxes,
                ha="right",
                va="top",
                fontsize=9,
                bbox={"facecolor": "white", "alpha": 0.8, "edgecolor": "none"},
            )
            print(
                f"{label}: {len(samples)} samples, age {min(ages):.3f}..{max(ages):.3f} s, "
                f"{len(jumps)} jumps > 1 s, {len(backwards)} backward"
            )
        fig.suptitle("ROS message timestamp age measured on the ROS host", fontsize=15)
        fig.text(
            0.5,
            0.945,
            f"Start {start_utc:%Y-%m-%d %H:%M:%S} UTC | age = callback time − header.stamp\n"
            "Red ×: timestamp step differs from elapsed reception time by more than 1 s | "
            "Black ▼: timestamp moved backward",
            ha="center",
            va="top",
            fontsize=10,
        )
        axes[-1].set_xlabel("Elapsed time since capture started (seconds)")
        fig.tight_layout(rect=(0.02, 0.02, 0.99, 0.91))
        fig.savefig(output_path, dpi=160)
    finally:
        plt.close(fig)
    return missing


def record(host, container, namespace, duration, transport, output_dir):
    if host.startswith("-") or any(char.isspace() for char in host):
        raise ValueError("invalid SSH host")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", container):
        raise ValueError("invalid Docker container name")
    try:
        import matplotlib  # noqa: F401
    except ImportError as exc:
        raise RuntimeError(
            "Matplotlib is required on the workstation; install python3-matplotlib"
        ) from exc

    output_dir.mkdir(parents=True, exist_ok=True)
    name = datetime.datetime.now(datetime.timezone.utc).strftime(
        "timestamps_%Y%m%dT%H%M%S_%fZ"
    )
    csv_path = output_dir / f"{name}.csv"
    image_path = output_dir / f"{name}.png"
    remote = shlex.join(
        [
            "docker",
            "exec",
            "-i",
            container,
            "bash",
            "-c",
            'source /opt/ros/jazzy/setup.bash && exec python3 - "$@"',
            "timestamp-monitor",
            "capture",
            "--namespace",
            namespace,
            "--duration",
            str(duration),
            "--transport",
            transport,
        ]
    )
    command = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", host, remote]
    script = Path(__file__).read_bytes()
    print(f"Recording {duration:g} seconds from {host}; CSV: {csv_path}", flush=True)
    with csv_path.open("xb") as output:
        try:
            result = subprocess.run(
                command, input=script, stdout=output, check=False, timeout=duration + 60
            )
        except (subprocess.TimeoutExpired, OSError) as exc:
            raise RuntimeError(
                f"capture failed; incomplete CSV retained at {csv_path}: {exc}"
            ) from exc
        if result.returncode not in (0, MISSING_STREAMS_EXIT):
            raise RuntimeError(
                f"capture failed with exit code {result.returncode}; "
                f"incomplete CSV retained at {csv_path}"
            )
    missing = plot_csv(csv_path, image_path)
    print(f"CSV: {csv_path}\nPlot: {image_path}")
    return missing


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    commands = result.add_subparsers(dest="command", required=True)
    record_parser = commands.add_parser(
        "record", help="capture on the robot and plot locally"
    )
    record_parser.add_argument(
        "--host", required=True, help="SSH destination, e.g. astro@waffle.local"
    )
    record_parser.add_argument(
        "--container", default="astro-ros-1", help="running robot ROS container"
    )
    record_parser.add_argument(
        "--output-dir", type=Path, default=Path("timestamp_reports")
    )
    capture_parser = commands.add_parser(
        "capture", help="capture locally as CSV on stdout"
    )
    for item in (record_parser, capture_parser):
        item.add_argument("--namespace", type=namespace_value, required=True)
        item.add_argument("--duration", type=positive_seconds, default=90.0)
        item.add_argument(
            "--transport", choices=("raw", "compressed"), default="compressed"
        )
    plot_parser = commands.add_parser("plot", help="plot an existing capture CSV")
    plot_parser.add_argument("csv", type=Path)
    plot_parser.add_argument(
        "--output", type=Path, help="PNG path; defaults to the CSV name with .png"
    )
    return result


def main():
    args = parser().parse_args()
    try:
        if args.command == "capture":
            missing = capture(args.namespace, args.duration, args.transport)
            if missing:
                print(
                    f"No messages received for: {', '.join(missing)}", file=sys.stderr
                )
                return MISSING_STREAMS_EXIT
            return 0
        if args.command == "record":
            missing = record(
                args.host,
                args.container,
                args.namespace,
                args.duration,
                args.transport,
                args.output_dir,
            )
        else:
            output = args.output or args.csv.with_suffix(".png")
            missing = plot_csv(args.csv, output)
            print(f"Plot: {output}")
        if missing:
            print(f"No messages received for: {', '.join(missing)}", file=sys.stderr)
            return 1
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
