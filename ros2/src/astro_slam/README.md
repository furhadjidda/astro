# astro_slam

Namespace-aware 2D Cartographer SLAM with a Madgwick-filtered IMU. The robot's
sensor/odometry bringup must already be running.

## Launch

```bash
ros2 launch astro_slam astro_slam.launch.py robot_namespace:=robot1
```

`robot_namespace` defaults to `ASTRO_ROBOT_NAMESPACE`, or `robot1` if that
environment variable is unset. Use the same namespace as `robot_bringup`.
Cartographer uses `map` as its global map frame and prefixes robot frames with
the selected namespace.

This launch starts the Madgwick filter, Cartographer, occupancy-grid publisher,
and RViz. Cartographer consumes the namespaced `scan` and `odom` topics plus
the filtered `imu/data` topic. It requires valid TF between the robot's
`<namespace>/odom`, `<namespace>/base_link`, and sensor frames.

The package's `config/ekf.yaml` is a reference file only; this launch does not
start `robot_localization`. The current SLAM input is a 2D laser scan, not the
OAK-D RGBD point cloud.

The opt-in `rtabmap_rgbd.launch.py` starts workstation RTAB-Map for OAK-D Lite
or D455 RGB-D mapping. Install `ros-jazzy-rtabmap-ros` on the workstation first;
it is intentionally not added to the robot image. The camera profile topics
and registration/TF requirements must be verified against the actual hardware
before use. Optional `image_transport:=compressed` also requires the
workstation's compressed RGB and compressed depth transport plugins and
matching robot publishers.

See the [SLAM guide](../../../docs/slam.md) for topic/frame requirements,
launch arguments, persistent database behavior, validation, and the laser-only
`astro_cartographer` alternative.
