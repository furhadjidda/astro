#!/usr/bin/env bash
set -euo pipefail

if (( $# > 1 )); then
    echo "Usage: $0 [distrobox-name]" >&2
    exit 2
fi

name="${1:-astro-jazzy}"
ros2_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

if ! command -v distrobox >/dev/null; then
    echo "Install distrobox and a supported container engine first." >&2
    exit 1
fi

if ! output="$(distrobox create --yes --name "$name" --image ros:jazzy-ros-base-noble)"; then
    printf '%s\n' "$output" >&2
    exit 1
fi
printf '%s\n' "$output"
if [[ "$output" == *"already exists"* ]]; then
    echo "Choose a new name; this script does not modify existing containers." >&2
    exit 1
fi

cd "$ros2_dir"
distrobox enter "$name" -- bash -s <<'SETUP'
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"

sudo -A apt-get update
sudo -A apt-get install -y \
    build-essential cmake git libssl-dev libudev-dev libusb-1.0-0-dev \
    libyaml-dev python3-catkin-pkg python3-colcon-common-extensions \
    python3-rosdep python3-vcstool \
    ros-jazzy-depthai-ros-v3 ros-jazzy-diagnostic-updater \
    ros-jazzy-librealsense2 ros-jazzy-micro-ros-msgs \
    ros-jazzy-realsense2-camera ros-jazzy-turtlebot3-msgs \
    ros-jazzy-foxglove-bridge ros-jazzy-plotjuggler-ros \
    ros-jazzy-rqt ros-jazzy-rqt-common-plugins ros-jazzy-rviz2 \
    ros-jazzy-rmw-cyclonedds-cpp

vcs import --skip-existing . < astro.repos
if ! git -C src/external/micro-ROS-Agent symbolic-ref -q HEAD | grep -Fxq refs/heads/jazzy; then
    echo "micro-ROS-Agent is not on the jazzy branch. Preserve any local changes, switch it to jazzy, and finish dependency setup as described in ros2/README.md." >&2
    exit 1
fi

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo -A rosdep init
fi
rosdep update
set +u
source /opt/ros/jazzy/setup.bash
set -u
sudo -A env "ROS_HOME=${ROS_HOME:-$HOME/.ros}" \
    ROS_DISTRO=jazzy ROS_VERSION=2 ROS_PYTHON_VERSION=3 \
    rosdep install --from-paths src --ignore-src --rosdistro jazzy \
    --as-root apt:false -r -y
SETUP

echo "Distrobox '$name' is ready. Enter it with: distrobox enter $name"
