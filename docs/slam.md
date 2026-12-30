---
layout: default
---
# Astro SLAM

Astro's Cartographer packages consume 2D laser scans. They do not currently use
the OAK-D RGBD point cloud. The OAK camera can publish RGBD inputs, but a
separate RGBD-capable SLAM package is needed to consume them; see the
[OAK-D Lite guide](../ros2/src/astro_oak_d_lite/README.md).

## Before launching

Start the robot's normal `robot_bringup` first, with the lidar and odometry
sources enabled. Keep its `robot_namespace` value consistent with the SLAM
launch. Astro defaults to `robot1`; `ASTRO_ROBOT_NAMESPACE` is also honored by
both launch files.

The SLAM nodes require:

- `<namespace>/scan` (`sensor_msgs/msg/LaserScan`)
- `<namespace>/odom` (`nav_msgs/msg/Odometry`)
- TF from `<namespace>/odom` to `<namespace>/base_link` and from the robot
  base to the laser frame

The Cartographer map frame is `map`. Robot frames in the Lua configuration are
prefixed using the selected namespace. Occupancy-grid and sensor topics are
resolved relative to the ROS namespace.

## Select a launch

Choose one launch, not both:

```bash
# Cartographer using laser scan and odometry only
ros2 launch astro_cartographer cartographer.launch.py robot_namespace:=robot1

# Cartographer with Madgwick-filtered IMU input
ros2 launch astro_slam astro_slam.launch.py robot_namespace:=robot1
```

`astro_slam` consumes `<namespace>/imu/data_raw` through the Madgwick filter and
remaps Cartographer's `imu` input to `<namespace>/imu/data`. The Cartographer
Lua config enables IMU use. If using a custom Lua config, preserve the
`ASTRO_ROBOT_NAMESPACE` frame-prefix behavior and enable the 2D IMU input.

Both launches open RViz and publish an occupancy grid. They do not start robot
bringup, save maps, or run Nav2. The optional `astro_slam/config/ekf.yaml` is a
reference only and is not launched by `astro_slam`.

The workstation web console can manage these launches, save an occupancy map,
and start saved-map Nav2 for wheels-lifted bench testing. See the
[workstation modes workflow](../tools/astro_web/README.md#workstation-mapping-and-navigation)
for prerequisites, map storage, and safety limitations.

## Tune or override

Both launches support:

| Argument | Default | Purpose |
|---|---|---|
| `robot_namespace` | `ASTRO_ROBOT_NAMESPACE` or `robot1` | ROS namespace and robot TF prefix |
| `cartographer_config_dir` | Package `config/` | Lua configuration directory |
| `configuration_basename` | `astro_lds_2d.lua` | Lua configuration file |
| `use_sim_time` | `false` | Use a simulation clock |
| `resolution` | `0.05` | Occupancy-grid cell size in metres |
| `publish_period_sec` | `1.0` | Occupancy-grid publish interval |

Use the same namespace in robot bringup and SLAM. For example, if bringup uses
`robot2`, launch SLAM with `robot_namespace:=robot2`.

## Verify the inputs and output

After launch, confirm the expected topics and TF are available:

```bash
ros2 topic info -v /robot1/scan
ros2 topic info -v /robot1/odom
ros2 topic info -v /robot1/map
ros2 run tf2_ros tf2_echo robot1/odom robot1/base_link
```

For the IMU-enabled launch, also verify the filter input and output:

```bash
ros2 topic info -v /robot1/imu/data_raw
ros2 topic info -v /robot1/imu/data
```

Replace `robot1` with the namespace selected at launch. If Cartographer does
not produce a map, first check scan/odometry publishers, their QoS, and the
required TF chain.
