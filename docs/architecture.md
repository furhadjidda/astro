# Astro System Architecture

## Overview

Astro is a TurtleBot3-based differential-drive robot built around a
**Raspberry Pi 4** running a ROS 2 Jazzy container. The Pi runs robot bringup,
SLAM and navigation; a development host builds and deploys the container.
Low-level sensor and motor I/O can run on **Zephyr ESP32-S3 boards** or, as an
alternative, Pico/FreeRTOS firmware. Both communicate with the Pi over
micro-ROS.

```mermaid
flowchart LR
    subgraph HOST[Development host]
        RVIZ[RViz or Foxglove]
        ROSBUILD[Build ARM64 ROS 2 image]
        ZEPBUILD[Build Zephyr firmware image]
    end

    subgraph PI[Raspberry Pi 4 + Docker]
        BRINGUP[robot_bringup]
        AGENT[micro_ros_agent]
        SLAM[SLAM and Nav2]
        LIDAR[RPLidar]
        CAM[Cameras]
    end

    subgraph MCU[Microcontroller]
        ZEP[Zephyr primary]
        PICO[Pico alternative]
    end

    HOST <-->|ROS 2 DDS, when needed| PI
    ROSBUILD -->|SSH upload| PI
    ZEPBUILD -->|SSH upload flasher image| PI
    PI -->|Flash via USB| ZEP
    ZEP <-->|micro-ROS UDP or serial| AGENT
    PICO <-->|micro-ROS UDP or serial| AGENT
    AGENT --> BRINGUP
    BRINGUP --> LIDAR
    BRINGUP --> CAM
    BRINGUP --> SLAM
```

This is the deployment sequence, not a host execution of the robot bringup:
the development host builds and ships images, while the Raspberry Pi loads
Docker and starts the container. In an integrated Zephyr deployment, the Pi
also stops the existing container and flashes the RAK board before restarting
ROS and checking firmware health.

## Data Flow — Key ROS 2 Topics

```mermaid
flowchart LR
    MCU[micro-ROS firmware]
    SENSOR[astro_sensor]
    TF[odom to base_footprint TF]
    DYN[astro_dynamixel_odometry]
    LIDAR[sllidar_node]
    RS[realsense2_camera]
    DAI[depthai_ros_driver]
    TELEOP[Teleoperation]

    MCU -->|Raw IMU, GNSS, odometry| SENSOR
    SENSOR -->|/imu, /gnss, /odom| TF
    LIDAR -->|/scan| TF
    RS -->|RGB, depth, IMU| TF
    DAI -->|RGB, depth, points| TF
    TELEOP -->|/cmd_vel| DYN
    DYN -->|/odom| TF
```

## TF Tree

```mermaid
flowchart TD
    MAP[map] --> ODOM[odom]
    ODOM --> FOOT[base_footprint]
    FOOT --> BASE[base_link]
    BASE --> IMU[imu_link]
    BASE --> LASER[laser]
    BASE --> CAM[camera_link]
    BASE --> LEFT[wheel_left_link]
    BASE --> RIGHT[wheel_right_link]
```

## Zephyr micro-ROS Node Deep Dive

For implementation-level diagrams and synchronization details, see
[micro-ROS Node Deep Dive](microros-node-deep-dive.md).

## Repository Layout

```text
astro/
├── firmware/
│   ├── zephyr/             Primary: Zephyr RTOS + micro-ROS
│   └── pico/               Alternative: FreeRTOS + micro-ROS
├── ros2/                   ROS 2 workspace for Raspberry Pi 4
├── tools/                  Development host utilities
├── config/                 udev rules and RViz layouts
└── docs/                   Documentation and images
```

## Hardware Configurations

| Config | Motors | Controller | Odometry |
|---|---|---|---|
| Burger | DC motors with encoders or Dynamixel | Depends on configured drive | Encoder ticks or Dynamixel feedback |
| Waffle | DYNAMIXEL XL430-W250-T | U2D2 | Dynamixel feedback |

Model selection alone does not choose the drive controller. See
[Robot models](robot-models.md).

## Build Targets

| Target | Command | Output |
|---|---|---|
| Zephyr app | `just zephyr astro_mcu_software rak` | Flashable ESP32-S3 image |
| Pico firmware | `just pico pico2_w` | `.uf2` file |
| ROS 2 host build | `just ros2` | Native install tree |
| Pi ARM64 image | `make -C ros2 build` | Docker image |

## CI Pipelines

| Workflow | Trigger | Coverage |
|---|---|---|
| `main.yml` | Push/PR | Pico firmware |
| `ros2.yml` | Push/PR | ROS 2 workspace |
| `zephyr.yml` | Push/PR | Zephyr apps |
| `pi4-cross-compile.yml` | Manual | ARM64 Docker build |
