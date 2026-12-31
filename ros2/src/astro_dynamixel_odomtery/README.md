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

`odom → base_footprint`

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `wheels.separation` | `0.287` | Distance between wheels in meters |
| `wheels.radius` | `0.033` | Wheel radius in meters |
| `cmd_vel_timeout` | `0.5` | Seconds without a velocity command before requesting a motor stop |
| `publish_odom_tf` | `true` | Publish odom-to-footprint TF; can be changed at runtime |
| `enable_diagnostics` | `true` | Poll and publish motor diagnostics |
| `diagnostics.temperature_warn_c` | `-1.0` | Temperature warning threshold; `-1` disables |
| `diagnostics.load_warn_percent` | `-1.0` | Absolute reported-load warning threshold; `-1` disables |

Wheel geometry and the command timeout are set at startup and must be finite and positive. The supplied model files use a
separation of 0.160 m for Burger and 0.287 m for Waffle and Waffle Pi;
all three use a 0.033 m radius. The values affect both wheel commands and
encoder odometry. Override them for a custom or calibrated design.

Disabling `publish_odom_tf` leaves encoder odometry messages, motor control,
and the command watchdog active. Another source must publish the transform.
Stop that source before restoring wheel TF; see the
[switching procedure](../../../docs/slam.md#switch-odometry-tf-ownership).

For example, run the node directly with the installed Burger configuration:

```bash
ros2 run astro_dynamixel_odometry astro_ros_odometry --ros-args \
  --params-file "$(ros2 pkg prefix astro_dynamixel_odometry)/share/astro_dynamixel_odometry/param/burger.yaml"
```

The other entries in the model files are not used by this node. Motor IDs,
encoder resolution, velocity units, and communication settings are currently
fixed for the XL430/U2D2 setup and must match the hardware.

### Command loss and encoder failures

Publish `cmd_vel` more frequently than `cmd_vel_timeout`. A steady-clock
watchdog checks every 50 ms and sends zero velocity to both motors after a
timeout, retrying failed stop writes until both succeed or a new command
arrives. The driver also attempts to stop both motors on normal shutdown
before disabling torque. Serial communication and other callbacks can delay
the watchdog; it cannot stop a motor if communication is lost, the process is
killed, or power fails. Use an independent hardware safety stop.

The first successful encoder pair establishes the baseline without publishing
odometry. The [XL430's continuous 32-bit positions](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/#present-position132)
are used to measure movement, including multiple turns. If either encoder read fails, the driver skips
odometry and TF publication and keeps both previous encoder baselines. On
recovery, reported velocity is averaged over the time since the last successful
pair of readings. The position difference assumes less than 2^31 ticks of travel
between successful pairs. An actuator reboot or position reset between readings
cannot be distinguished from movement and can make recovered odometry invalid.

### Motor diagnostics

The existing driver owns the serial port and publishes left and right statuses
to `/diagnostics`. It reads XL430 control and telemetry registers in alternating
steps every 0.5 seconds, so each register block is refreshed every 2 seconds.
Values include torque enabled, hardware error bits, reported load, velocity,
voltage and temperature, plus read failures and ages. The XL430 load is an
estimate, not a measured torque. Missing or stale readings are not reported as
healthy. Thresholds are disabled until configured; hardware errors, failed
reads and disabled torque are reported independently of thresholds.

Diagnostic reads share the same serial executor as motor control and have not
been verified on your hardware. Lift or secure the wheels before testing and
verify that telemetry polling does not interfere with commands or odometry.
Diagnostics are not a safety stop.
