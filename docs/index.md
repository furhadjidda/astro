---
layout: default
---
# Astro — A TurtleBot3-Based ROS 2 Robot

[![Pico Firmware CI](https://github.com/furhadjidda/astro/actions/workflows/main.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/main.yml)
[![ROS 2 CI (Jazzy)](https://github.com/furhadjidda/astro/actions/workflows/ros2.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/ros2.yml)
[![Zephyr CI](https://github.com/furhadjidda/astro/actions/workflows/zephyr.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/zephyr.yml)

> **Warning** — This is a work in progress with frequent updates.

<img src="images/atro.jpeg" alt="Astro Robot" width="250">

Astro is a differential-drive robot built on the TurtleBot3 platform, powered by a **Raspberry Pi 4** running ROS 2 Jazzy in an Ubuntu 24.04 container. The Pi host remains Ubuntu 22.04. Low-level sensor I/O and motor control run on microcontrollers (Raspberry Pi Pico or Zephyr-based boards) communicating via **micro-ROS**.

## Documentation

Choose a part of the guide:

| Part | Goal | Start here |
|---|---|---|
| **1. Get running** | Clone, configure Burger or Waffle, build and flash firmware, deploy Docker, launch, and troubleshoot | [Getting Started](01-getting-started.md) |
| **2. Understand the system** | Learn compute boundaries, ROS graph, transports, middleware, TF, timing, and configuration | [System Design](02-system-design.md) |
| **3. Work with nodes** | Change or debug a ROS 2 package or firmware application | [Node Reference](03-node-reference.md) |

### Detailed references

| Document | Description |
|---|---|
| [Robot Cheat Sheet](robot-cheat-sheet.md) | Fast colored command reference for host, Pi, Docker, firmware, and ROS 2 |
| [Build, Flash, and Use](build-flash-use.md) | Canonical setup, build, flash, deployment, launch, and cleanup commands |
| [Pi 4 Setup](../ros2/docs/PI_SETUP.md) | Host setup, persistent devices, Docker, and ARM64 deployment |
| [Deployment Troubleshooting](../ros2/docs/TROUBLESHOOTING.md) | Docker, ROS, micro-ROS, devices, and diagnostics |
| [Architecture](architecture.md) | System diagram, data flow, TF tree, and build targets |
| [micro-ROS Node Deep Dive](microros-node-deep-dive.md) | micro-ROS implementation diagrams and Wi-Fi synchronization |
| [ROS 2 Packages](ros2-packages.md) | ROS 2 package catalog and launch arguments |
| [Pico Firmware](pico-firmware.md) | Pico applications, drivers, builds, and flashing |
| [Zephyr Firmware](zephyr-firmware.md) | Zephyr applications, boards, builds, and debugging |
| [Hardware Setup](hardware-setup.md) | udev rules, device symlinks, RViz, and hardware commands |
| [Repository Tools](tools.md) | Repository utilities and dependencies |

## System Overview

| Layer | Hardware | Software |
|-------|----------|----------|
| **Compute** | Raspberry Pi 4 (4 GB) | Ubuntu 22.04 host, ROS 2 Jazzy/Noble container |
| **Microcontroller** | Pico W / Pico 2W / ESP32-S3 (RAK, Adafruit) | FreeRTOS or Zephyr RTOS + micro-ROS |
| **Lidar** | RPLidar A1M8 or C1 | `sllidar_ros2` |
| **Depth Camera** | Intel RealSense D455 | `realsense2_camera` |
| **AI Camera** | OAK-D Lite | `depthai-ros` |
| **IMU** | BNO055 (Pico) / IIM-42652 (Zephyr) | micro-ROS sensor node |
| **GNSS** | PA1010D (MTK3333) | micro-ROS GNSS node |
| **ToF Sensor** | VL53L0X | micro-ROS sensor node |
| **Drive (DC)** | 12V 60RPM gearmotor + Waveshare driver | `pico_differential_drive_node` |
| **Drive (Servo)** | DYNAMIXEL XL430-W250-T + U2D2 | `astro_dynamixel_odometry` |

### Robot Configurations

| Burger (DC Motors) | Waffle (Dynamixel) |
|---|---|
| ![burger](images/astro_urdf_burger.png) | ![waffle](images/astro_urdf_waffle.png) |

## Getting Started

### Development host

Clone and initialize:

```bash
git clone git@github.com:furhadjidda/astro.git
cd astro
git submodule update --init --recursive
```

Create the ignored Zephyr network configuration before building firmware:

```bash
cp firmware/zephyr/app_microros_node/local.conf.example \
  firmware/zephyr/app_microros_node/local.conf
```

Edit `firmware/zephyr/app_microros_node/local.conf` with the Pi IP address,
Wi-Fi SSID/password, and UDP port `8888`. Verify hardware-specific USB serial
numbers in `config/udev/99-custom.rules` and
`config/udev/99-rak-esp32s3.rules` before installing udev rules.

Build and test ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
just ros2-deps
just ros2
source ros2/install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

Build the primary Zephyr firmware:

First install the [Zephyr 4.4 host environment](zephyr-firmware.md#development-host-environment-zephyr-440):
Python 3.12+, the firmware venv, SDK 1.0.1, and the ESP32-S3 compiler.
`just zephyr-init` alone does not install them.

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
just zephyr-init
python -m pip install "setuptools<80"
just zephyr app_microros_node rak
```

Do not run the robot bringup launch on the host unless the host is directly
connected to the robot's devices and micro-ROS transport.

### Robot deployment

Run deployment from `ros2/` on the development host:

```bash
make setup-buildx
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle
```

Use `ROBOT_MODEL=burger` for the Burger. The Pi container starts
`robot_base.launch.py` automatically. Flash Zephyr firmware separately with
`just zephyr-microros-rak`.

## Acknowledgments

- [Matthieu M / Fox Bot](https://www.instructables.com/Build-Your-Own-Turtblebot-Robot/) — Odometry design & 3D-printed parts
- [Build Your Own TurtleBot 3 Backbone](https://hackaday.io/project/167074-build-your-own-turtlebot-3-backbone)
- [mjwhite8119 — Robots](https://mjwhite8119.github.io/Robots/twr-model-part1)
- [Xbox Controllers on Raspberry Pi](https://www.thegeekpub.com/16265/using-xbox-one-controllers-on-a-raspberry-pi/)
