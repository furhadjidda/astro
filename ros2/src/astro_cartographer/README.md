# astro_cartographer

Standalone 2D Cartographer launch for LaserScan and wheel-odometry inputs. It
does not start robot bringup or use IMU data.

## Launch

```bash
ros2 launch astro_cartographer cartographer.launch.py robot_namespace:=robot1
```

`robot_namespace` defaults to `ASTRO_ROBOT_NAMESPACE`, or `robot1` if that
environment variable is unset. Use the same namespace as `robot_bringup`;
Cartographer's robot frames and relative topics are resolved inside that
namespace. The map TF frame remains `map`.

Cartographer requires live `scan`, `odom`, and TF between the robot's
`<namespace>/odom`, `<namespace>/base_link`, and laser frames. It publishes the
occupancy grid and opens RViz. This package is LaserScan-based; it does not
consume the OAK-D RGBD point cloud.

For the full topic/frame contract, launch arguments, validation commands, and
the IMU-enabled alternative, see the [SLAM guide](../../../docs/slam.md).
