# astro_oak_d_lite

Headless OAK-D Lite (DepthAI v3) camera launcher with RGB-only and RGBD modes.

## Launch Files

- `rgb_stereo_smoke.launch.py` — Starts the driver in `rgb` or `rgbd` mode (defaults to `rgbd`)
- `rviz_depthai.launch.py` — Opens RViz with a DepthAI point cloud visualization config

## Usage

```bash
ros2 launch astro_oak_d_lite rgb_stereo_smoke.launch.py
ros2 launch astro_oak_d_lite rviz_depthai.launch.py
```

For a normal camera feed without stereo depth or point-cloud processing:

```bash
ros2 launch astro_oak_d_lite rgb_stereo_smoke.launch.py camera_mode:=rgb
```

For RGBD SLAM inputs (color, stereo depth, camera calibration, and point cloud):

```bash
ros2 launch astro_oak_d_lite rgb_stereo_smoke.launch.py camera_mode:=rgbd
```

This starts the camera, not a SLAM algorithm. Configure your RGBD SLAM node to
subscribe to the driver's image and camera-info topics. With the default name
and `rs_compat:=False`, the topics include `/oak/rgb/image_raw`,
`/oak/rgb/camera_info`, `/oak/stereo/image_raw`, `/oak/stereo/camera_info`,
and (RGBD only) `/oak/rgbd/points`. Check them with `ros2 topic list`.

The current Astro `astro_slam` and `astro_cartographer` packages are configured
for 2D `LaserScan` input and do not consume these RGBD topics. Use an
RGBD-capable SLAM package for the OAK-D stream; see the
[Astro SLAM guide](../../../docs/slam.md).

Both profiles default to 640x400 at 10 FPS for conservative USB bandwidth.
For application-specific resolution, frame rate, exposure, or depth settings,
copy the selected YAML profile and pass `params_file:=/absolute/path/camera.yaml`.
The parameter file replaces the selected profile, so keep its pipeline type
consistent with `camera_mode`. The `/**` parameter selector supports custom
camera names; use a node-specific selector if customizing a multi-camera setup.

`name`, `parent_frame`, `cam_pos_x/y/z` (metres), and
`cam_roll/pitch/yaw` (radians) configure the camera TF tree and mounting pose.
The standalone parent defaults to `oak_parent_frame`; connect it to your robot
TF tree or pass `parent_frame:=base_link`. Device calibration supplies the
camera model and internal transforms automatically, including for OAK-D Lite.
The camera state publisher runs as a separate process so the mount transform is
published even when the camera is launched inside a robot namespace.

Install the ROS distribution's `depthai-ros-v3` package before launching
(`ros-jazzy-depthai-ros-v3` on Jazzy). It is already included in the project's
ROS Docker images.
