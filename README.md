# Astro — A TurtleBot3-Based ROS 2 Robot

[![Pico Firmware CI](https://github.com/furhadjidda/astro/actions/workflows/main.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/main.yml)
[![ROS 2 CI (Jazzy)](https://github.com/furhadjidda/astro/actions/workflows/ros2.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/ros2.yml)
[![Zephyr CI](https://github.com/furhadjidda/astro/actions/workflows/zephyr.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/zephyr.yml)

> **Warning** — This is a work in progress with frequent updates.

<img src="docs/images/atro.jpeg" alt="Astro Robot" width="250">

Astro is a differential-drive robot built on the TurtleBot3 platform, powered by a **Raspberry Pi 4** running a **ROS 2 Jazzy Noble container on Ubuntu 22.04**. **Zephyr is the primary firmware platform**; Raspberry Pi Pico/FreeRTOS firmware remains available as an alternative. Both communicate with ROS 2 through **micro-ROS**.

## Quick Links

Start with the guide that matches the task:

| Part | Goal | Start here |
|---|---|---|
| **1. Get running** | Clone, configure Burger or Waffle, build and flash firmware, deploy Docker, launch, and troubleshoot | [Getting Started](docs/01-getting-started.md) |
| **2. Understand the system** | Learn compute boundaries, ROS graph, transports, middleware, TF, timing, and configuration | [System Design](docs/02-system-design.md) |
| **3. Work with nodes** | Change or debug a ROS 2 package or firmware application | [Node Reference](docs/03-node-reference.md) |

### Detailed references

| Document | Description |
|----------|-------------|
| [Robot Cheat Sheet](docs/robot-cheat-sheet.md) | Fast colored command reference for host, Pi, Docker, firmware, and ROS 2 |
| [ROS 2 Docker Development](ros2/README.md) | Build, deploy, update, and debug the Pi 4 robot container |
| [Build, Flash, and Use](docs/build-flash-use.md) | Canonical setup, build, flash, deployment, launch, and cleanup commands |
| [Pi 4 Setup](ros2/docs/PI_SETUP.md) | Host setup, persistent devices, Docker, and ARM64 deployment |
| [Deployment Troubleshooting](ros2/docs/TROUBLESHOOTING.md) | Docker, ROS, micro-ROS, devices, and diagnostics |
| [Architecture](docs/architecture.md) | System diagram, data flow, TF tree, and build targets |
| [micro-ROS Node Deep Dive](docs/microros-node-deep-dive.md) | micro-ROS component, deployment, class, sequence, and activity diagrams |
| [ROS 2 Packages](docs/ros2-packages.md) | ROS 2 package catalog and launch arguments |
| [Pico Firmware](docs/pico-firmware.md) | Pico applications, drivers, builds, and flashing |
| [Zephyr Firmware](docs/zephyr-firmware.md) | Zephyr applications, boards, builds, and debugging |
| [Hardware Setup](docs/hardware-setup.md) | udev rules, device symlinks, RViz, and hardware commands |
| [Repository Tools](docs/tools.md) | Repository utilities and dependencies |
| [Diagram Authoring](docs/DIAGRAMS.md) | Mermaid diagrams in documentation |
| [Bill of Materials](BOM.md) | Parts list with purchase links |

## System Overview

| Layer | Hardware | Software |
|-------|----------|----------|
| **Compute** | Raspberry Pi 4 (4 GB) | Ubuntu 22.04 host, ROS 2 Jazzy in an Ubuntu 24.04 container |
| **Primary Microcontroller** | ESP32-S3 (RAK / Adafruit) | Zephyr RTOS + micro-ROS |
| **Alternative Microcontroller** | Pico W / Pico 2W | FreeRTOS + micro-ROS |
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
| ![burger](docs/images/astro_urdf_burger.png) | ![waffle](docs/images/astro_urdf_waffle.png) |

## Workflows

### Required setup immediately after cloning

Before building Zephyr firmware, complete
[Zephyr 4.4 host setup](docs/zephyr-firmware.md#development-host-environment-zephyr-440)
(Python 3.12+, firmware venv, SDK 1.0.1, ESP32-S3 compiler). Then create the
ignored local configuration from the
[template](firmware/zephyr/app_microros_node/local.conf.example) and set the
network settings for the physical robot:

```bash
test -e firmware/zephyr/app_microros_node/local.conf || \
  cp firmware/zephyr/app_microros_node/local.conf.example \
     firmware/zephyr/app_microros_node/local.conf
```

Edit `firmware/zephyr/app_microros_node/local.conf` and set:

```ini
CONFIG_MICROROS_AGENT_IP="<Raspberry Pi IP reachable by the board>"
CONFIG_MICROROS_AGENT_PORT="8888"
CONFIG_MICROROS_WIFI_SSID="<Wi-Fi network name>"
CONFIG_MICROROS_WIFI_PASSWORD="<Wi-Fi password>"
```

`local.conf` is git-ignored and must not be committed. It is compiled into
Zephyr firmware, so rebuild and reflash after changing any value:

```bash
git check-ignore -v firmware/zephyr/app_microros_node/local.conf
```

The device-specific RAK udev symlinks are also hardware-specific. Before
first flashing, inspect and update serial numbers in
[config/udev/99-rak-esp32s3.rules](config/udev/99-rak-esp32s3.rules), following
[Hardware Setup](docs/hardware-setup.md).

There are two different development locations. Do not run the Pi bringup command on a desktop unless the desktop also has the required ROS 2 workspace and hardware.

```mermaid
flowchart TD
    HOST[Development host]
    ROSIMG[Build ARM64 ROS 2 image]
    PI[Raspberry Pi 4]
    ROS[ROS 2 container]
    ZEP[Zephyr board]

    HOST --> ROSIMG
    ROSIMG -->|Upload image over SSH| PI
    PI --> ROS

    ZEPF[Optional: build Zephyr firmware]
    HOST --> ZEPF
    ZEPF -->|Upload flasher image and flash through Pi USB| ZEP
    ZEP -->|micro-ROS UDP| ROS
```

Native ROS 2 builds and tests happen only on the development host. They are
not part of the Pi deployment sequence. The normal robot deployment sequence
is:

1. The development host builds the ARM64 ROS 2 image.
2. The host transfers the image to the Raspberry Pi over SSH.
3. Docker starts the ROS 2 container on the Pi.

For an integrated Zephyr deployment, `make deploy ... FLASH_FIRMWARE=1`
first builds and transfers the ROS image and firmware flasher image, stops the
existing ROS container, flashes the RAK board through the Pi USB connection,
then restarts and health-checks the ROS container.

### Host development

Clone and initialize the repository:

```bash
git clone git@github.com:furhadjidda/astro.git
cd astro
git submodule update --init --recursive
```

Build and test the ROS 2 workspace inside the Ubuntu 24.04 `astro-jazzy`
distrobox described in [the ROS 2 setup guide](ros2/README.md):

```bash
source /opt/ros/jazzy/setup.bash
cd ros2
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
cd ..
```

Build the primary Zephyr firmware:

After the [one-time host installation](docs/zephyr-firmware.md#development-host-environment-zephyr-440),
activate the environment in each new firmware terminal. `just zephyr-init`
only initializes workspace dependencies and blobs, not the venv or SDK.

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
just zephyr-init
python -m pip install "setuptools<80"
just zephyr app_microros_node rak
```

### Flash and run the robot

On the Pi, secure or lift the wheels. From the **development host**, deploy ROS 2 in Docker:

```bash
cd ros2
make setup-buildx
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle
make logs PI=pi.local PI_USER=ubuntu
```

Use `ROBOT_MODEL=burger` for the DC-motor configuration.

The Pi container starts `robot_base.launch.py` automatically. For an attached Zephyr board, flash the firmware from the host:

```bash
cd ..
just zephyr-microros-rak
```

The Zephyr firmware must use the Pi's reachable IP and UDP port `8888`.
The complete workflow is in [Get Astro Running](docs/01-getting-started.md).

## Acknowledgments

- [Matthieu M / Fox Bot](https://www.instructables.com/Build-Your-Own-Turtblebot-Robot/) — Odometry design & 3D-printed parts
- [Build Your Own TurtleBot 3 Backbone](https://hackaday.io/project/167074-build-your-own-turtlebot-3-backbone)
- [mjwhite8119 — Robots](https://mjwhite8119.github.io/Robots/twr-model-part1)
- [Xbox Controllers on Raspberry Pi](https://www.thegeekpub.com/16265/using-xbox-one-controllers-on-a-raspberry-pi/)
