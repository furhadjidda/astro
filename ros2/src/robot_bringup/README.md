# robot_bringup

Main launch package for Astro. Orchestrates all hardware drivers and transforms.

## Launch

```bash
ros2 launch robot_bringup robot_base.launch.py \
    enable_lidar:=true \
    enable_microros:=true \
    enable_realsense:=false \
    enable_dynamixel:=false \
    microros_dev:=/dev/pimoroni_pico_2W
```

Set `ASTRO_ROBOT_MODEL=burger` before launching to use the burger URDF,
and matching Dynamixel wheel parameters; `waffle` is
the default. The separate navigation launch reads the same environment variable
on its own machine.

LiDAR selection is independent of the robot model. The default `lidar_model:=c1`
uses 460800 baud and `Standard` mode. Select `lidar_model:=a1` for an A1/A1M8
to use 115200 baud and the lidar's typical scan mode:

```bash
ros2 launch robot_bringup robot_base.launch.py lidar_model:=a1
```

### RealSense D455 camera

Native bringup enables the existing D455 RGB feed by default (424x240 at 15 FPS,
depth and IMU disabled). Docker deployment defaults it off; enable it for either
Burger or Waffle with `make deploy ... ENABLE_REALSENSE=true`, or use the WebUI's
**Enable RealSense D455** checkbox and **Build & deploy**.
No separate image is needed: the runtime image already contains the driver.
See the [deployment guide](../../README.md) for firmware and overlay workflows.
For aligned RGB-D, select `realsense_camera_mode:=rgbd` in native bringup or
`REALSENSE_CAMERA_MODE=rgbd` in deployment; the WebUI provides the same mode
selector. RGB remains the default. Verify registration and camera TF on hardware.

[`config/realsense.yaml`](config/realsense.yaml) turns off global time sync and
depth thermal compensation. Failed time sync on the Pi left image timestamps
about 71.6 minutes behind. These settings do not stop the camera control
timeouts, and camera timestamps can drift from the robot clock. Check timestamps
before mapping and depth accuracy on a warm camera.

When enabled, bringup connects `<robot_namespace>/base_link` to the D455
driver's unprefixed `camera_link`. Its default pose is all zeros and is
**unmeasured: use it only for stationary testing, not navigation or mapping
accuracy claims**. For native bringup, supply the measured mounting
translation in metres and roll, pitch and yaw in radians using
`realsense_cam_pos_x`, `realsense_cam_pos_y`, `realsense_cam_pos_z`,
`realsense_cam_roll`, `realsense_cam_pitch`, and `realsense_cam_yaw`.
The current Pi Compose deployment uses the zero defaults and does not expose
these arguments; a measured pose requires updating its launch configuration.
Since `camera_link` is unprefixed, multiple D455 robots on the same ROS domain
can conflict. Confirm the driver's actual frame names and TF ownership before
using this setup. Deploying updated bringup is required before a running Pi
uses the new transform.

### OAK-D Lite camera

Enable the OAK camera in place of RealSense for a normal RGB feed:

```bash
ros2 launch robot_bringup robot_base.launch.py \
    enable_realsense:=false enable_oak:=true oak_camera_mode:=rgb
```

For color + stereo depth and point clouds as RGBD SLAM inputs:

```bash
ros2 launch robot_bringup robot_base.launch.py \
    enable_realsense:=false enable_oak:=true oak_camera_mode:=rgbd \
    oak_cam_pos_x:=0.10 oak_cam_pos_z:=0.20
```

Replace the example mount coordinates with your measured camera pose; the
defaults are zero and do not describe the physical mount. Bringup attaches the
camera's calibration-based TF tree to the namespaced `base_link` using the
DepthAI camera state publisher.
This launches the camera only; start and configure your SLAM or robot-control
application separately. OAK and RealSense enable flags are independent, so both
can be enabled if needed.

For application-specific settings, pass
`oak_params_file:=/absolute/path/camera.yaml`. This replaces the mode's default
profile; keep the YAML pipeline consistent with `oak_camera_mode`.
See the [camera package guide](../astro_oak_d_lite/README.md) for profiles,
topics, and runtime dependencies.

For the Pi Docker deployment, use `make deploy ... ENABLE_OAK=true
OAK_CAMERA_MODE=rgb` (or `rgbd`); see the
[deployment guide](../../README.md#deploy-to-the-pi).

Both use `/dev/rplidar` by default. Explicit `serial_port`, `serial_baudrate`,
and `scan_mode` arguments still override the defaults. For example, use
`scan_mode:="''"` to select the typical mode from the command line.
Burger deployments using an A1 must now explicitly pass `lidar_model:=a1`.

## Launch Arguments

Direct launches default to serial. The Pi Compose deployment overrides this
to UDP on port 8888; see the [Pi deployment guide](../../README.md).

| Argument | Default | Description |
|----------|---------|-------------|
| `enable_microros` | `true` | Start micro-ROS agent |
| `enable_lidar` | `true` | Start RPLidar driver |
| `lidar_model` | `c1` | RPLidar model: `a1` (A1/A1M8) or `c1`; sets baudrate and scan-mode defaults |
| `enable_realsense` | `true` | Start RealSense D455 camera |
| `realsense_camera_mode` | `rgb` | `rgb` for color only; `rgbd` for aligned color and depth |
| `realsense_cam_pos_x/y/z` | `0.0` | D455 mounting translation in metres; zero is unmeasured |
| `realsense_cam_roll/pitch/yaw` | `0.0` | D455 mounting rotation in radians; zero is unmeasured |
| `enable_oak` | `false` | Start OAK-D Lite camera |
| `oak_camera_mode` | `rgb` | `rgb` for color only; `rgbd` for color, depth, and point cloud |
| `oak_params_file` | Mode-specific camera YAML | Override camera profile |
| `oak_name` | `oak` | Camera node name and TF prefix |
| `oak_parent_frame` | `<robot_namespace>/base_link` | Parent frame for camera TF |
| `oak_cam_pos_x/y/z` | `0.0` | Measured mounting translation in metres |
| `oak_cam_roll/pitch/yaw` | `0.0` | Measured mounting rotation in radians |
| `enable_dynamixel` | `true` | Start Dynamixel servo driver with odometry |
| `publish_odom_tf` | `true` | Publish robot odometry TF; disable only after arranging another owner |
| `enable_diagnostics` | `true` | Monitor host, sensor streams, firmware and Dynamixel |
| `diagnostics_config` | `astro_sensor/config/diagnostics.yaml` | Sensor and host diagnostics parameters |
| `diagnostics_disk_path` | `/` | Filesystem path for disk usage; Compose uses `/host/root` |
| `enable_foxglove` | `false` | Start Foxglove bridge on `127.0.0.1:8765` |
| `microros_transport` | `serial` | micro-ROS transport: `serial` or `udp` |
| `microros_dev` | `/dev/ttyACM0` | Serial device for micro-ROS agent |
| `microros_udp_port` | `8888` | UDP port (when transport=udp) |

## Nodes Launched

- `micro_ros_agent` — Bridge between micro-ROS (Pico/Zephyr) and ROS 2
- `astro_odometry_tf_broadcaster` — Publishes `odom → base_footprint` TF from odometry (only when `enable_dynamixel:=false`; otherwise the Dynamixel node publishes it)
- `astro_dynamixel_odometry` — Dynamixel servo driver (when enabled)
- `sllidar_node` — RPLidar driver (when enabled)
- `robot_state_publisher` + `joint_state_publisher` — URDF-based TF tree
- `realsense2_camera` — Intel RealSense D455 (when enabled)
- `realsense_mount_tf` — Static base-to-D455 `camera_link` transform (when enabled)
- `depthai_ros_driver_v3` — OAK-D Lite RGB or RGBD camera (when enabled)
- `foxglove_bridge` — Foxglove WebSocket bridge (when enabled)
- `ros_time_publisher` — 1 kHz clock for micro-ROS sync
- `astro_sensor` — Sensor timestamp synchronization
- `astro_diagnostics` — Standard host, sensor and source-health diagnostics
- Static TF publishers from `base_link` to `imu_link`, `laser`, `camera_link` (the URDF provides `base_footprint → base_link`)

`publish_odom_tf:=false` gates the Dynamixel TF or the fallback broadcaster,
not wheel messages or motor control. The parameter can also be changed on the
running publisher, but returns to its launch setting on restart. A missing
odometry TF prevents consumers from locating the robot; see the
[safe visual-odometry switching steps](../../../docs/slam.md#switch-odometry-tf-ownership).
