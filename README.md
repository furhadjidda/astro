# Astro: ROS 2 differential-drive robot

[![ROS 2 CI](https://github.com/furhadjidda/astro/actions/workflows/ros2.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/ros2.yml)
[![Zephyr CI](https://github.com/furhadjidda/astro/actions/workflows/zephyr.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/zephyr.yml)
[![Pico CI](https://github.com/furhadjidda/astro/actions/workflows/main.yml/badge.svg)](https://github.com/furhadjidda/astro/actions/workflows/main.yml)

Astro runs ROS 2 Jazzy in a container on a Raspberry Pi and uses micro-ROS
firmware for sensors and, depending on the hardware, drive control. The
repository contains Burger and Waffle configurations; other hardware requires
adaptation. This project is a work in progress.

![Illustration of Burger and Waffle differential-drive layouts](images/turtlebot3_burger_waffle_differential_drive.png)

## Start here

| Goal | Guide |
|---|---|
| Clone, configure, flash and deploy | [Getting started](docs/01-getting-started.md) |
| Choose or adapt a robot and understand build flow | [Robot models and builds](docs/robot-models.md) |
| Use the browser console | [Astro Fleet Console](tools/astro_web/README.md) |
| Use scripts without the console | [Standalone tools](docs/tools.md) |
| Visualize or operate using Foxglove | [Foxglove](docs/foxglove.md) |
| Find architecture, firmware and troubleshooting references | [Documentation index](docs/index.md) |

## How it fits together

```mermaid
flowchart LR
    HOST[Development host<br/>CLI or local web console] -->|Build ARM64 image and deploy over SSH| PI[Pi<br/>ROS 2 container]
    HOST -->|Build and flash firmware| MCU[Zephyr or Pico board]
    MCU <-->|micro-ROS over UDP or serial| PI
    PI <-->|Foxglove Bridge WebSocket| FOX[Foxglove]
```

The CLI, web console and Foxglove are independent operator paths: none is
required to start the others. Hardware-facing operations still require the
appropriate robot, ROS environment, network and permissions.

> Secure or lift the wheels before starting, flashing, deploying or commanding
> a robot. Never commit Wi-Fi credentials.

## Quick start

These commands clone the repository; they do not complete robot setup. For a
first deployment, follow [Getting started](docs/01-getting-started.md) from
the prerequisites through verification.

On the development host:

```bash
git clone https://github.com/furhadjidda/astro.git
cd astro
git submodule update --init --recursive
```

The Pi host normally runs Ubuntu 22.04; the ROS container runs Ubuntu 24.04
and ROS 2 Jazzy.

## Pre-commit checks

Install `pre-commit` and PyYAML in your Python environment, then enable the
repository hook:

```bash
python3 -m pip install pre-commit PyYAML
pre-commit install
```

The hooks check whitespace, YAML, merge markers and added file sizes; Ruff
checks Python and organizes imports, Ruff formats Python, and clang-format
formats C/C++. The firmware flasher tests run when a file under
`ros2/firmware-flasher/` or
`ros2/tests/test_firmware_flasher.py` is staged. Run all checks across the
repository with `pre-commit run --all-files`.
