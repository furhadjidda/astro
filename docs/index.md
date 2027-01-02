---
layout: default
---
# Astro documentation

Astro combines a Raspberry Pi running ROS 2 Jazzy, a micro-ROS controller and
robot-specific sensors and drive hardware.

![Burger and Waffle layouts](images/turtlebot3_burger_waffle_differential_drive.png)

New to Astro? Start with [Getting started](01-getting-started.md) and follow
its steps in order. It covers the one-time host and Pi setup, firmware, ROS 2
deployment, and verification.

## Choose a task

| Task | Guide |
|---|---|
| Set up a checkout and deploy a robot | [Getting started](01-getting-started.md) |
| Select or adapt a model; understand compilation and deployment | [Robot models and builds](robot-models.md) |
| Start and validate laser-based SLAM | [SLAM guide](slam.md) |
| Operate from a browser | [Astro Fleet Console](../tools/astro_web/README.md) |
| Run RViz or rqt on the host | [Distrobox GUI setup](../ros2/README.md#run-rviz-and-rqt-in-distrobox) |
| Run individual scripts | [Standalone tools](tools.md) |
| Connect Foxglove | [Foxglove](foxglove.md) |
| Look up commands | [Robot cheat sheet](robot-cheat-sheet.md) |
| Diagnose deployment | [Troubleshooting](../ros2/docs/TROUBLESHOOTING.md) |

## References

| Area | Guide |
|---|---|
| System and interfaces | [System design](02-system-design.md), [architecture](architecture.md), [node reference](03-node-reference.md), [ROS 2 packages](ros2-packages.md) |
| Build and deploy | [Build, flash and use](build-flash-use.md), [ROS 2 development](../ros2/README.md), [Pi setup](../ros2/docs/PI_SETUP.md) |
| Firmware | [Zephyr](zephyr-firmware.md), [Pico](pico-firmware.md), [micro-ROS internals](microros-node-deep-dive.md) |
| Hardware | [Hardware setup](hardware-setup.md), [bill of materials](../BOM.md) |
| Diagrams | [Diagram authoring](DIAGRAMS.md) |
