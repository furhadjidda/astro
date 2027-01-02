# Hardware Setup

## udev Rules

Project udev rules live in `config/udev/`. They create device names on the Pi,
which Docker then exposes to the ROS container. These rules can match
device-specific serial numbers or change host-wide permissions. Review and
adjust them for the connected hardware before installing; for the full Pi
procedure, see [Pi setup](../ros2/docs/PI_SETUP.md#persistent-device-names).

If the repository is available on the Pi, run this from its root on the Pi
host after reviewing the rules:

```bash
sudo install -m 0644 config/udev/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo udevadm settle
```

If the repository is not on the Pi, follow the extraction and installation
steps in [Pi setup](../ros2/docs/PI_SETUP.md#persistent-device-names).

### Identifying device serial numbers

Each udev rule matches a specific USB device by serial number. To find yours:

```bash
udevadm info --name=/dev/ttyACM0 --attribute-walk | grep -i "ATTRS{serial}"
```

Update `99-custom.rules` with the correct `ATTRS{serial}` for your Pico boards.

### Device symlinks

After udev rules are installed, devices appear at predictable paths:

| Symlink | Device |
|---------|--------|
| `/dev/pimoroni_pico_2W` | Pimoroni Pico 2W |
| `/dev/pimoroni_pico_inventor` | Pimoroni Pico Inventor |
| `/dev/raspberry_pico` | Standard Raspberry Pi Pico |
| `/dev/rak_19001_esp32s3` | RAK19001 ESP32-S3 |
| `/dev/rak_19007_esp32s3` | RAK19007 ESP32-S3 |
| `/dev/rplidar` | RPLidar A1M8 / C1 |

The listed names are created by rules in this repository. A stable Dynamixel
name must be configured for the connected adapter; see
[Pi setup](../ros2/docs/PI_SETUP.md#persistent-device-names). Verify the
actual paths with `ls -l /dev/serial/by-id/` and `ls -l /dev/`.

## RViz Configurations

Pre-configured RViz layouts in `config/rviz/`:

- `astro_all_sensors.rviz` — Full sensor visualization (lidar, camera, IMU, TF)

## Useful Commands

### Static transforms (manual, for debugging)

```bash
# Odometry
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 1 odom base_footprint

# IMU
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map imu_frame
```

### Launching lidar standalone

Source a ROS 2 environment containing `sllidar_ros2` first, and connect the
lidar to the machine running the command.

```bash
ros2 launch sllidar_ros2 view_sllidar_a1_launch.py scan_mode:=Standard
```

### Visualizing IMU in RViz

```bash
sudo apt install ros-$ROS_DISTRO-imu-tools
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map imu_frame
```
