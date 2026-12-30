# Part 2: Astro System Design

This section describes how the robot is assembled logically: hardware,
process boundaries, ROS graph, configuration, timing, and data flow. Use it
before changing a launch file or integrating a new sensor.

## Compute and process boundaries

| Boundary | Responsibility | Main transport |
|---|---|---|
| Raspberry Pi 4 | ROS 2 bringup, SLAM, navigation, cameras, lidar, visualization | ROS 2/DDS |
| Zephyr board (primary) or Pico W/Pico 2W (alternative) | Real-time sensor I/O, motor/odometry I/O, micro-ROS publishers | Serial or UDP micro-ROS |
| Dynamixel U2D2 | Two-servo position/velocity feedback and commands | USB serial on Pi |
| Host workstation | Native build, cross-build, visualization, SSH/Docker operations | Network + USB |

The primary runtime graph is:

```mermaid
flowchart LR
    HW[Sensors and motors]
    FW[Zephyr micro-ROS node<br/>Primary]
    AGENT[micro_ros_agent]
    ROS[ROS 2 nodes<br/>Odometry, TF, lidar, cameras, SLAM, navigation]
    UI[Operator tools and teleoperation]

    HW --> FW
    FW -->|Serial or UDP micro-ROS| AGENT
    AGENT --> ROS
    UI <--> ROS
```

## Robot model selection

| Setting | Burger | Waffle |
|---|---|---|
| URDF | `astro_robot_description/urdf/burger.urdf` | `astro_robot_description/urdf/waffle.urdf` |
| Example drive | DC motors with Pico, or a separately configured Dynamixel drive | DYNAMIXEL XL430-W250-T |
| Example odometry source | Encoder ticks or Dynamixel position feedback | Dynamixel position feedback |
| Wheel separation | 0.160 m | 0.287 m |
| Wheel radius | 0.033 m | 0.033 m |

Direct ROS launch:

```bash
export ASTRO_ROBOT_MODEL=burger
# or: export ASTRO_ROBOT_MODEL=waffle
```

Docker deployment:

```bash
make -C ros2 deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=burger
```

The model does not detect or select a motor controller: Dynamixel is enabled by
default for both models. See [Robot models](robot-models.md) before deploying
different hardware.

LiDAR model selection is independent of the robot model:

```bash
lidar_model:=a1   # A1/A1M8, 115200 baud
lidar_model:=c1   # C1, 460800 baud
```

## Primary runtime graph

`robot_base.launch.py` is the primary bringup entry point. It starts only the
selected hardware and supporting nodes:

- `micro_ros_agent` for serial or UDP micro-ROS transport
- `astro_sensor` to synchronize micro-ROS sensor timestamps
- `ros_time_publisher` to publish the shared ROS clock
- `astro_odometry_tf_broadcaster` to publish `odom -> base_footprint` when `enable_dynamixel:=false`
- `astro_dynamixel_odometry` for Waffle/Dynamixel odometry
- `sllidar_node` for A1 or C1 lidar
- `realsense2_camera` for RealSense D455 when enabled
- `robot_state_publisher` for the selected URDF
- Static TF publishers for base, IMU, lidar, and camera frames

See [Architecture Diagrams](architecture.md) for system, data-flow, and TF
visualizations.

## Key ROS interfaces

| Interface | Direction | Purpose |
|---|---|---|
| `/robot1/cmd_vel` | Consumer: namespaced drive | Differential-drive velocity command |
| `/robot1/odom` | Producer: encoder/Dynamixel | Robot odometry |
| `/robot1/scan` | Producer: RPLidar | Laser scan |
| `/imu/data` or IMU package topic | Producer: microcontroller/camera pipeline | Orientation and angular/linear rates |
| `/camera/*` | Producer: RealSense/DepthAI | RGB and depth data |
| `/tf`, `/tf_static` | Broadcasters and consumers | Coordinate transforms |

Always verify actual topic names with:

```bash
ros2 node list
ros2 topic list
ros2 topic info -v /robot1/odom
ros2 topic info -v /robot1/scan
```

Replace `robot1` with the configured namespace.

## ROS middleware and domains

The Docker deployment defaults to:

- `ROS_DOMAIN_ID=10`
- `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`

Every machine that must discover the Pi's nodes should use the same domain and
a compatible middleware. The micro-ROS agent remains Fast DDS and the firmware
uses `rmw_microxrcedds`; that boundary must be checked explicitly.

## Data and time synchronization

`ros_time_publisher` publishes `/ros_time`, allowing micro-ROS clients to
synchronize their clocks with the ROS 2 system. `astro_sensor_publisher`
re-stamps received sensor data so downstream nodes receive ROS-time-compatible
messages.

## Configuration locations

| Configuration | Location |
|---|---|
| Robot bringup arguments | `ros2/src/robot_bringup/launch/robot_base.launch.py` |
| Burger URDF | `ros2/src/astro_robot_description/urdf/burger.urdf` |
| Waffle URDF | `ros2/src/astro_robot_description/urdf/waffle.urdf` |
| Dynamixel parameters | `ros2/src/astro_dynamixel_odomtery/param/burger.yaml`, `.../param/waffle.yaml` |
| Navigation parameters | `ros2/src/astro_navigation/param/burger.yaml`, `.../param/waffle.yaml` |
| Docker Compose | `ros2/docker-compose.yml` |
| Device rules | `config/udev/` |
| Pi deployment rules and runtime | `ros2/docs/PI_SETUP.md`, `ros2/Makefile` |
| Zephyr boards/apps | `firmware/zephyr/boards/`, `firmware/zephyr/app_*` |

## Design troubleshooting

| Symptom | Likely boundary to inspect |
|---|---|
| `/odom` exists but motors do not move | Dynamixel/Pico drive node, device path, model, and torque state |
| `TF` lookup fails | Model URDF, robot_state_publisher, odometry broadcaster, static transforms |
| Host cannot discover Pi topics | DDS domain/RMW/network/firewall and bridge |
| Firmware is connected to the wrong host | Micro-ROS agent IP/port and Pi reachability |
| Sensor has no data | Firmware, serial/UDP transport, sensor node, and ROS topic QoS |

Continue with [Pi Deployment Troubleshooting](../ros2/docs/TROUBLESHOOTING.md)
or go to [Part 3: Working with Nodes](03-node-reference.md).
