# Part 3: Working with Nodes

This reference is for engineers changing or debugging an individual component.
Start with the package README, then use the launch file, source package,
configuration, and tests listed below.

## ROS 2 bringup and robot state

| Package | Responsibility | Details |
|---|---|---|
| `robot_bringup` | Select hardware nodes and static transforms | [Package README](../ros2/src/robot_bringup/README.md) |
| `astro_robot_description` | Burger/Waffle URDF and robot state | [Package README](../ros2/src/astro_robot_description/README.md) |
| `astro_odometry_tf_broadcaster` | Broadcast `odom -> base_footprint` when `enable_dynamixel:=false` | [Package README](../ros2/src/astro_odometry_tf_broadcaster/README.md) |
| `astro_dynamixel_odomtery` | Dynamixel drive and encoder-style odometry | [Package README](../ros2/src/astro_dynamixel_odomtery/README.md) |

The Pi Docker deployment starts this launch automatically. Do not run it on a
host that is not directly connected to the required hardware. For a direct
hardware launch on the Pi:

```bash
ros2 launch robot_bringup robot_base.launch.py \
  enable_lidar:=true \
  enable_microros:=true \
  enable_realsense:=false \
  enable_dynamixel:=true
```

Inspect the package graph:

```bash
ros2 node list
ros2 topic list -t
ros2 topic hz /robot1/odom
ros2 topic hz /robot1/scan
ros2 run tf2_tools view_frames
```

## Sensors and timing

| Package | Responsibility | Details |
|---|---|---|
| `astro_sensor_publisher` | Re-stamp synchronized micro-ROS sensor messages | [Package README](../ros2/src/astro_sensor_publisher/README.md) |
| `ros_time_publisher` | Publish `/ros_time` for micro-ROS clock sync | [Package README](../ros2/src/ros_time_publisher/README.md) |
| `astro_ros_agent_watcher` | Restart/recover the micro-ROS agent | [Package README](../ros2/src/astro_ros_agent_watcher/README.md) |
| `astro_oak_d_lite` | OAK-D smoke test and RGB/depth visualization | [Package README](../ros2/src/astro_oak_d_lite/README.md) |

## Mapping and navigation

| Package | Responsibility | Details |
|---|---|---|
| `astro_slam` | Cartographer SLAM with IMU filtering | [Package README](../ros2/src/astro_slam/README.md) |
| `astro_cartographer` | Standalone Cartographer launch | [Package README](../ros2/src/astro_cartographer/README.md) |
| `astro_navigation2` | Nav2 navigation with a prepared map | [Package README](../ros2/src/astro_navigation/README.md) |
| `astro_teleop_twist_joy` | Xbox/controller publishing of `cmd_vel` | [Package README](../ros2/src/astro_teleop_twist_joy/README.md) |

In workstation navigation mode, use RViz **2D Pose Estimate** promptly after
starting Nav2. AMCL needs the robot's approximate position and heading before
it can publish the `map` transform. If navigation has already timed out, stop
and restart the mode, then set the pose. See the [workstation workflow](../tools/astro_web/README.md#workstation-mapping-and-navigation).

Example:

```bash
ros2 launch astro_slam astro_slam.launch.py
ros2 launch astro_navigation2 navigation2.launch.py
ros2 launch astro_teleop_twist_joy teleop.launch.py
```

## Pico firmware nodes

| Node | Responsibility |
|---|---|
| `pico_differential_drive_node` | DC motor PID control, encoder odometry, and `cmd_vel` |
| `pico_bno055_node` | BNO055 IMU data |
| `pico_gnss_node` | PA1010D GNSS/NMEA data |
| `pico_sensors_node` | Combined sensor application |
| `pico_micro_ros_example_app` | Minimal micro-ROS connection test |

Build and test:

```bash
just pico pico_w
just pico pico2_w
just pico-test
```

See [Pico Firmware](pico-firmware.md) and the
[Pico sensor README](../firmware/pico/sensor_drivers/README.md).

## Zephyr firmware applications

Zephyr is the primary firmware platform.

| Application | Responsibility |
|---|---|
| `astro_mcu_software` | Network/serial micro-ROS sensor node |
| `app_sensor_node` | Combined sensor application |
| `app_bluetooth` | BLE application |
| `app_sd_card_fs` | SD-card data logging |
| `app_examples` | Board and driver examples |

Build:

```bash
just zephyr-init
just zephyr astro_mcu_software rak
just zephyr app_sensor_node feather
```

See [Zephyr Firmware](zephyr-firmware.md).

## Diagrams

- [System and data-flow architecture](architecture.md)
- [micro-ROS implementation deep dive](microros-node-deep-dive.md)
- [Mermaid diagram authoring guide](DIAGRAMS.md)

## Standard debugging workflow

1. Confirm a live `/odom`, `/scan`, or other expected topic.
2. Record the node, publisher/subscriber count, and QoS.
3. Check the static and dynamic TF tree.
4. Verify the selected robot model and hardware configuration.
5. Check device paths and udev on the Pi.
6. Inspect process logs, firmware logs, and micro-ROS transport.
7. Secure/lift the wheels before restarting a motor node.

Useful commands:

```bash
ros2 node list
ros2 topic info -v /robot1/odom
ros2 topic echo --once --qos-reliability best_effort /robot1/odom
ros2 topic echo --once --qos-reliability best_effort /robot1/scan
ros2 run tf2_ros tf2_echo robot1/odom robot1/base_link
ros2 run tf2_tools view_frames
```

Replace `robot1` with the deployed namespace.
