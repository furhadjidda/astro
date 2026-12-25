# astro_sensor_publisher

Sensor synchronization node that re-stamps raw micro-ROS messages with the current ROS clock time and applies EMA smoothing to IMU data.

## Node: `sensor_sync_node`

### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/bno055_imu_raw` | `sensor_msgs/Imu` | Raw IMU from micro-ROS |
| `/ublox_gnss_raw` | `sensor_msgs/NavSatFix` | Raw GNSS from micro-ROS |
| `/odom_raw` | `nav_msgs/Odometry` | Raw odometry from micro-ROS |

### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/imu/data_raw` | `sensor_msgs/Imu` | Time-synced raw IMU |
| `/imu` | `sensor_msgs/Imu` | EMA-smoothed IMU (α=0.1) |
| `/gnss` | `sensor_msgs/NavSatFix` | Time-synced GNSS fix |
| `/odom` | `nav_msgs/Odometry` | Time-synced odometry |

## Node: `astro_diagnostics`

`robot_base.launch.py` starts this node by default. It publishes standard
`diagnostic_msgs/DiagnosticArray` messages on the global `/diagnostics` topic.
The sensor checks subscribe to the **raw** topics, not the synchronized
`/gnss` output, whose existing callback does not copy the received fix fields.

The node reports Pi CPU usage and thermal-zone temperature, RAM and swap, and
filesystem usage; raw IMU and GNSS rates, freshness and data validity; and
watchdogs for expected firmware and motor diagnostics. A missing temperature
file or filesystem produces a warning instead of a zero reading. GNSS reports
fix status and covariance type; firmware reports HDOP when a fix supplies a
nonzero value and satellite count when the satellite callback has provided one.

Firmware sends standard diagnostic arrays on the namespaced
`astro/firmware_diagnostics` topic using best-effort QoS. This node relays them
reliably to `/diagnostics`, so ordinary reliable subscribers can receive them.
Firmware records sensor-read failures, publish attempts, publish failures and
last error codes for each enabled IMU and GNSS device. Totals reset on firmware
restart; windowed publish failures cover the interval since the last successful
firmware diagnostic publish. A successful `rcl_publish` call does not confirm
delivery. If the board, transport, or relay stops, the Pi-side watchdog reports
the missing source; it cannot determine which part failed. The watchdog itself
requires an external diagnostics consumer to detect that this node has stopped.

Inspect the output with:

```bash
ros2 topic echo /diagnostics
```

The standard levels are OK, WARN, ERROR and STALE. This node reports WARN while
waiting for a source, ERROR after its timeout, and WARN for no GNSS fix or a
sustained low receive rate. If desired, run a separately configured ROS
diagnostic aggregator to group statuses and mark missing publishers STALE.

### Configuration

The default [diagnostics.yaml](config/diagnostics.yaml) expects IIM42652 and
u-blox; BNO055 and MTK3333 are disabled. Match these switches to the actual
firmware overlay. Copy the file to a robot-specific location and launch with
`diagnostics_config:=/path/to/diagnostics.yaml`. Rates, timeouts and the
watchdog timeout are adjustable there. `enable_microros:=false` disables the
sensor checks and firmware watchdog; `enable_dynamixel:=false` disables the
motor watchdog. `enable_diagnostics:=false` disables this node and motor
polling.

CPU, temperature, memory and disk warning thresholds default to `-1.0`
(disabled); tune them from measurements. A stationary IIM42652 acceleration
spike check is also disabled by default. Set
`streams.iim42652_imu_raw.stationary_spike_limit_m_s2` to a non-negative value
only during stationary testing: ordinary motion can exceed the limit. The check
compares acceleration magnitude with 9.81 m/s² and is not applied to BNO055's
linear-acceleration output.

`diagnostics_disk_path` selects the measured filesystem; it defaults to `/` for
direct launches. The supplied Compose deployment mounts the Pi's root at
`/host/root` read-only and selects that path. This makes the host filesystem
readable from the container; remove the mount and change the launch argument if
that access is not acceptable. `/proc` and `/sys` measurements describe what
the container can see and can differ under other container configurations.
