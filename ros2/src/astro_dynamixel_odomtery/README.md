# astro_dynamixel_odomtery

Dynamixel XL430-W250-T servo driver with differential-drive odometry.

Controls two Dynamixel servos (left ID=1, right ID=2) via the Dynamixel SDK over `/dev/dynamixel_u2d2`. Reads encoder positions at 10 Hz and computes diff-drive odometry.

## Node: `odometry_node`

### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `cmd_vel` | `geometry_msgs/Twist` | Velocity commands |

### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `odom` | `nav_msgs/Odometry` | Encoder-based odometry |

### TF Broadcast

`odom → base_link`

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `wheels.separation` | `0.287` | Distance between wheels in meters |
| `wheels.radius` | `0.033` | Wheel radius in meters |

Both values are set at startup and must be finite and positive. The supplied model files use a
separation of 0.160 m for Burger and 0.287 m for Waffle and Waffle Pi;
all three use a 0.033 m radius. The values affect both wheel commands and
encoder odometry. Override them for a custom or calibrated design.

For example, run the node directly with the installed Burger configuration:

```bash
ros2 run astro_dynamixel_odometry astro_ros_odometry --ros-args \
  --params-file "$(ros2 pkg prefix astro_dynamixel_odometry)/share/astro_dynamixel_odometry/param/burger.yaml"
```

The other entries in the model files are not used by this node. Motor IDs,
encoder resolution, velocity units, and communication settings are currently
fixed for the XL430/U2D2 setup and must match the hardware.
