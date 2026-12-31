"""Own a ROS launch in the Distrobox until the console closes its input pipe."""

import argparse
import ctypes
import fcntl
import json
import os
import select
import signal
import subprocess
import sys
import time
from pathlib import Path


def emit(message):
    try:
        print(message, flush=True)
    except BrokenPipeError:
        pass


def parent_death_signal():
    parent = os.getppid()
    libc = ctypes.CDLL(None, use_errno=True)
    # Linux interrupts the launch if the supervisor itself is killed.
    if libc.prctl(1, signal.SIGINT, 0, 0, 0) != 0:
        raise OSError(ctypes.get_errno(), "prctl(PR_SET_PDEATHSIG) failed")
    if os.getppid() != parent:
        os.kill(os.getpid(), signal.SIGINT)


def signal_group(pid, sig):
    try:
        os.killpg(pid, sig)
        return True
    except ProcessLookupError:
        return False


def supervise(command, lock_path, stop_command=None):
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    with open(lock_path, "a", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            emit("ERROR: another console owns a workstation mode")
            return 1
        try:
            process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
                preexec_fn=parent_death_signal,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            emit(f"ERROR: could not start ROS launch: {exc}")
            return 1
        emit("ASTRO_MODE_STARTED")
        while not stopping and process.poll() is None:
            readable, _, _ = select.select([sys.stdin.buffer], [], [], 0.2)
            if readable and not os.read(sys.stdin.fileno(), 1024):
                stopping = True

        signal_group(process.pid, signal.SIGINT)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and signal_group(process.pid, 0):
            process.poll()
            time.sleep(0.1)
        if signal_group(process.pid, signal.SIGKILL):
            emit("WARNING: ROS process group required SIGKILL")
        process.wait()
        if stop_command:
            try:
                result = subprocess.run(stop_command, timeout=6, check=False)
                if result.returncode:
                    emit("WARNING: zero-velocity request failed")
            except (OSError, subprocess.TimeoutExpired) as exc:
                emit(f"WARNING: zero-velocity request failed: {exc}")
        if not stopping:
            emit(f"ERROR: ROS launch exited unexpectedly ({process.returncode})")
            return 1
        emit("ASTRO_MODE_STOPPED")
        return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("map", "map_imu", "navigate", "rtabmap"))
    parser.add_argument("namespace")
    parser.add_argument("model", choices=("burger", "waffle"))
    parser.add_argument("lock")
    parser.add_argument("map", nargs="?")
    parser.add_argument("--parameters")
    parser.add_argument("--camera-profile", choices=("oak", "d455"))
    parser.add_argument("--odometry-mode", choices=("wheel", "rgbd"))
    parser.add_argument(
        "--image-transport", choices=("raw", "compressed"), default="raw"
    )
    parser.add_argument("--database-path")
    args = parser.parse_args()
    parameters = json.loads(args.parameters) if args.parameters else {}
    if args.mode == "navigate":
        if not args.map:
            parser.error("navigate requires a map")
        command = [
            "ros2",
            "launch",
            "tools/astro_web/bench_navigation.launch.py",
            f"robot_namespace:={args.namespace}",
            f"robot_model:={args.model}",
            f"map:={args.map}",
        ]
        for key in (
            "linear_speed",
            "angular_speed",
            "linear_accel",
            "angular_accel",
            "progress_distance",
            "progress_time",
            "goal_distance",
            "goal_angle",
        ):
            if key in parameters:
                command.append(f"{key}:={parameters[key]}")
        stop_command = [
            "ros2",
            "topic",
            "pub",
            "--once",
            "--wait-matching-subscriptions",
            "1",
            "--max-wait-time-secs",
            "3",
            f"/{args.namespace}/cmd_vel",
            "geometry_msgs/msg/Twist",
            "{}",
        ]
    elif args.mode == "rtabmap":
        if not (args.camera_profile and args.odometry_mode and args.database_path):
            parser.error("rtabmap requires camera profile, odometry mode and database")
        command = [
            "ros2",
            "launch",
            "astro_slam",
            "rtabmap_rgbd.launch.py",
            f"robot_namespace:={args.namespace}",
            f"camera_profile:={args.camera_profile}",
            f"odometry_mode:={args.odometry_mode}",
            f"image_transport:={args.image_transport}",
            f"database_path:={args.database_path}",
        ]
        stop_command = None
    else:
        package, launch = (
            ("astro_slam", "astro_slam.launch.py")
            if args.mode == "map_imu"
            else ("astro_cartographer", "cartographer.launch.py")
        )
        command = [
            "ros2",
            "launch",
            package,
            launch,
            f"robot_namespace:={args.namespace}",
        ]
        if parameters:
            command.extend(
                [
                    f"resolution:={parameters['map_resolution']}",
                    f"publish_period_sec:={parameters['map_publish_period']}",
                ]
            )
        stop_command = None
    return supervise(command, Path(args.lock), stop_command)


if __name__ == "__main__":
    sys.exit(main())
