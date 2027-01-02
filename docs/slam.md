---
layout: default
---
# Astro SLAM

Astro's Cartographer packages consume 2D laser scans. They do not currently use
the OAK-D RGBD point cloud. The OAK camera can publish RGBD inputs, but a
separate RGBD-capable SLAM package is needed to consume them; see the
[OAK-D Lite guide](../ros2/src/astro_oak_d_lite/README.md).

## RTAB-Map 3D RGB-D mapping (workstation)

RTAB-Map is an opt-in workstation launch for independent 3D mapping sessions
with the Burger OAK-D Lite or Waffle RealSense D455. It is separate from the
Cartographer and Nav2 launches and does not change robot bringup defaults.
Install the Jazzy workstation dependency before use:

```bash
sudo apt install ros-jazzy-rtabmap-ros
```

On the robot, use `robot_bringup` with the matching camera enabled. For the
D455, enable its aligned RGB-D profile explicitly:

```bash
ros2 launch robot_bringup robot_base.launch.py \
  robot_namespace:=robot1 enable_realsense:=true \
  realsense_camera_mode:=rgbd enable_oak:=false
```

For the OAK-D Lite, select `enable_oak:=true oak_camera_mode:=rgbd` instead.
For Compose deployment, select **Enable RealSense D455** and `rgbd` under
**RealSense camera** in the Web UI, or pass `ENABLE_REALSENSE=true
REALSENSE_CAMERA_MODE=rgbd` to `make deploy`. This requires deployment; it
does not change an already running robot service.
Then, on the workstation, start RTAB-Map for the same namespace and profile:

```bash
# Burger OAK-D Lite
ros2 launch astro_slam rtabmap_rgbd.launch.py \
  robot_namespace:=robot1 camera_profile:=oak

# Waffle D455
ros2 launch astro_slam rtabmap_rgbd.launch.py \
  robot_namespace:=robot1 camera_profile:=d455
```

Alternatively, connect to the robot in the workstation console and use its
**RTAB-Map** tab, which starts and stops the same launch, saves session output and lets you download logs. It stores named
databases under `~/.local/share/astro/rtabmap/<namespace>/`; reusing a session
name reopens and modifies that database. See the
[console guide](../tools/astro_web/README.md#rtab-map-rgb-d-tab).

`image_transport:=compressed` opts into compressed RGB and compressedDepth
input; raw remains the default. Install
`ros-jazzy-compressed-image-transport` and
`ros-jazzy-compressed-depth-image-transport` on the workstation. The robot
must provide the selected RGB topic's `/compressed` and registered depth
topic's `/compressedDepth` streams. Workstation relays decode them locally
before RTAB-Map subscribes; the `qos` setting controls relay input reliability
as well. Test publisher availability, synchronization, CPU and network load
on each robot. Missing streams are not silently replaced with raw images.

The launch defaults to `odometry_mode:=wheel`, uses `<namespace>/odom`, and
lets RTAB-Map own `map -> odom`; the existing odometry source must be the sole
owner of `<namespace>/odom -> <namespace>/base_footprint`. The URDF connects
`base_footprint -> base_link`. `odometry_mode:=rgbd` instead publishes visual
odometry on `/<namespace>/visual_odom` and owns the same odom-to-footprint TF;
wheel messages remain on `/<namespace>/odom`. Set `visual_odom_topic` to
override the visual topic, and `base_frame` only if its TF parentage is
compatible. The launch does not start, stop, or reconfigure robot-side services.

### Switch odometry TF ownership

First deploy the updated robot driver and build the updated workstation
workspace. The robot still publishes wheel TF by default. Stop navigation and
other SLAM processes, secure the robot, and check its TF tree before switching.
For a robot using the Dynamixel driver, explicitly disable only its TF:

```bash
# Use the robot's ROS domain and namespace; robot1 is an example.
ros2 param get /robot1/astro_ros_odometry publish_odom_tf
ros2 param set /robot1/astro_ros_odometry publish_odom_tf false
ros2 param get /robot1/astro_ros_odometry publish_odom_tf
```

The last command must report `false`. If Dynamixel is disabled, use the
fallback node `/robot1/odometry_tf_broadcaser` instead. Also stop any other
publisher of the same TF edge. This parameter does not disable wheel odometry
messages, motor commands, or the motor watchdog. After the change, there is no
odom-to-base TF until visual odometry successfully publishes one; do not use
navigation while the TF is missing or unverified. Start the workstation launch
with `odometry_mode:=rgbd` or select visual odometry in the console.

To return to wheel mode, **stop visual odometry first**, set the same parameter
to `true`, and confirm the wheel TF is present before restarting other modes.
The runtime parameter resets to its deployed value on robot restart.
Alternatively, deploy with `PUBLISH_ODOM_TF=false`, or clear **Publish robot
odometry TF** in the deployment profile and explicitly deploy; this makes the
disabled state persist across restarts. Restore that deployment setting to
`true` for a persistent return to wheel TF. Saving a profile or selecting
visual mode alone does not change the running robot. Never enable both TF
publishers at once.

Check `ros2 run tf2_ros tf2_echo robot1/odom robot1/base_footprint`, the
visual-odometry topic and RTAB-Map logs while stationary. A valid TF at one
instant does not prove image-time synchronization or tracking. The earlier
visual session also reported insufficient inliers and RGB/depth timing
mismatch; this ownership change does not establish that either is resolved.

The database is retained at
`~/.ros/rtabmap/<namespace>_session.db` on the workstation, or at the supplied
`database_path`. Each launch reuses its database; it never requests deletion.
Use a distinct `database_path` for each independent mapping session. The
included RTAB-Map launch opens its visualization tools; use RTAB-Map's 3D
export controls to export a point cloud or mesh from a completed database.

These are configurable topic presets, not verified live inputs. The documented
OAK stereo topic is not proof that its depth is registered to RGB, and the
D455 topic/frame names depend on the installed driver and namespace. Before
mapping, inspect the actual topic names, encodings, dimensions, camera
calibration, alignment, timestamps, offered QoS, and TF at image timestamps.
Confirm a unique `odom -> base_footprint` authority and stop other `map -> odom`
publishers for the session. RealSense-enabled robot bringup connects
`<namespace>/base_link` to the driver's unprefixed `camera_link`; the default
zero mounting pose is unmeasured and suitable only for stationary testing,
not navigation or mapping accuracy claims. Set the measured mounting pose as
described in the [robot bringup guide](../ros2/src/robot_bringup/README.md).
The unprefixed D455 frames can conflict when multiple robots share a ROS
domain. Deploy updated bringup before checking the new TF on the robot:

```bash
ros2 run tf2_ros tf2_echo robot1/base_link camera_link
ros2 run tf2_ros tf2_echo robot1/base_link camera_color_optical_frame
```

Replace `robot1` with the actual namespace and verify the optical frame name.
This TF fix does not correct camera timestamp jumps; synchronized host and
container clocks alone do not ensure valid camera hardware timestamps.
Investigate camera/driver timestamp errors before expecting reliable mapping.
Override topic arguments or correct the measured mount/TF configuration when
observations differ from these examples.

### Inspect D455 timestamps

Run the monitor from the workstation's sourced ROS 2 Jazzy environment. The
workstation must use the correct `ROS_DOMAIN_ID` and DDS/network configuration
to discover the robot. Select the robot profile to use its camera topic layout:

```bash
# Waffle: RealSense D455
python3 tools/ros_timestamp_monitor.py --robot waffle --namespace robot1

# Burger: OAK-D Lite
python3 tools/ros_timestamp_monitor.py --robot burger --namespace robot_burger_1
```

The namespace must match the running robot configuration. Waffle uses
`<namespace>/camera/camera/...` RealSense topics; Burger uses
`<namespace>/oak/...` OAK-D topics. Odometry is read from `<namespace>/odom`
for both. The workstation needs ROS Jazzy message packages and Matplotlib
(`python3-matplotlib`), but does not need SSH access or a robot-side Docker
command. The run saves timestamped CSV and PNG files under
`timestamp_reports/` by default.

Compressed RGB and compressedDepth topics are monitored by default. Use
`--transport raw` to subscribe to raw image topics, `--duration` to change
the default 90-second sample, or `--output-dir` to choose where reports are
saved. If a stream is absent, the plot marks it and the command exits nonzero
rather than silently treating the capture as complete.

The plot shows workstation callback time minus each message's header timestamp;
this age includes delivery and callback delays, not just clock error. Increasing
age can indicate message delays or a difference in the publisher's clock.
Each stream reports mean (average) age and sample standard deviation in seconds
in the terminal and on its plot panel. Standard deviation is shown as n/a when
fewer than two messages arrive.
Queueing, dropped messages, or multiple publishers can affect observations;
inspect the CSV and camera/driver logs before attributing a cause.
The workstation clock should remain synchronized with the robot when
interpreting message age. The checked Burger camera and odometry nodes reported
`use_sim_time: False`; verify the active Waffle publishers separately if their
timestamp age appears unexpected.

Approximate synchronization and best-effort sensor QoS are provisional defaults;
measure the streams and override `approx_sync` or `qos` when warranted. Raw
RGB-D transport can exceed Wi-Fi capacity. Validate each robot independently
with representative recordings before claiming live mapping feasibility;
this launch does not establish registration, transport, tracking, loop closure,
or map accuracy. No robot motion, deployment, or live-service restart is part
of this setup.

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
and start saved-map Nav2 for wheels-lifted bench testing. It can stay connected
to several robots but runs one of these modes at a time across all of them. See the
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
