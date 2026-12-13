# Part 1: Get Astro Running

This is the operator and onboarding guide. It starts at a fresh clone and
progresses through model selection, firmware, ROS 2, Docker deployment, and
troubleshooting. Run commands from the repository root unless a code block
states another directory.

## Choose a robot configuration

| Configuration | Drive hardware | Microcontroller/firmware path | ROS model |
|---|---|---|---|
| **Burger** | DC motors with encoder-based differential drive | Pico W/Pico 2W or a supported Zephyr board | `burger` |
| **Waffle** | DYNAMIXEL XL430-W250-T servos | Pico/Zephyr sensors plus Dynamixel U2D2 | `waffle` |

Set the model when launching ROS 2:

```bash
export ASTRO_ROBOT_MODEL=waffle
# Use export ASTRO_ROBOT_MODEL=burger for the DC-motor configuration.
```

The Docker deployment selects the model with `ROBOT_MODEL`:

```bash
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=burger
```

## Clone the repository

Use SSH for a normal contributor checkout:

```bash
git clone git@github.com:furhadjidda/astro.git
cd astro
git submodule update --init --recursive
just
```

HTTPS is also available:

```bash
git clone https://github.com/furhadjidda/astro.git
cd astro
git submodule update --init --recursive
```

## Configure local Zephyr settings before the first build

Every clone needs a private Zephyr overlay. The example file is
`firmware/zephyr/app_microros_node/local.conf.example`; copy it to the ignored
`local.conf` and fill in the robot network values:

```bash
test -e firmware/zephyr/app_microros_node/local.conf || \
  cp firmware/zephyr/app_microros_node/local.conf.example \
     firmware/zephyr/app_microros_node/local.conf
```

Edit `firmware/zephyr/app_microros_node/local.conf`:

```ini
CONFIG_MICROROS_AGENT_IP="<Pi IPv4 address reachable over Wi-Fi>"
CONFIG_MICROROS_AGENT_PORT="8888"
CONFIG_MICROROS_WIFI_SSID="<Wi-Fi SSID>"
CONFIG_MICROROS_WIFI_PASSWORD="<Wi-Fi password>"
```

Find the Pi address from the Pi:

```bash
ip -4 -br addr
```

Use the address of the network interface reachable by the board, not a Docker
bridge address or the development-host address. `local.conf` is compiled into
the firmware and is git-ignored:

```bash
git check-ignore -v firmware/zephyr/app_microros_node/local.conf
```

Do not commit or paste this file into issues or support messages.
Rebuild and reflash after every change.

## Local configuration inventory

Configure these values immediately after cloning or before hardware setup:

| Configuration | Location | Required values |
|---|---|---|
| Zephyr Wi-Fi and micro-ROS agent | `firmware/zephyr/app_microros_node/local.conf` | Pi IP, UDP port, Wi-Fi SSID, Wi-Fi password |
| Pico udev symlinks | `config/udev/99-custom.rules` | Actual Pico USB serial numbers |
| RAK udev symlinks | `config/udev/99-rak-esp32s3.rules` | Actual RAK USB serial numbers |
| RPLidar/DYNAMIXEL devices | [Pi Setup](../ros2/docs/PI_SETUP.md) | Device vendor, product, serial or stable `ID_PATH` |
| Robot model | Deployment command | `ROBOT_MODEL=burger` or `ROBOT_MODEL=waffle` |

`local.conf` is ignored by Git. The udev files are tracked and contain
hardware serial numbers, so update or replace their rules only for the actual
physical devices. Inspect USB attributes before editing:

```bash
udevadm info --name=/dev/ttyACM0 --attribute-walk | grep -i "ATTRS{serial}"
udevadm info --name=/dev/ttyUSB0 --attribute-walk | grep -Ei "ATTRS{idVendor}|ATTRS{idProduct}|ATTRS{serial}"
ls -l /dev/serial/by-id/
```

## Set up persistent device names

Install udev rules on the machine that owns the physical USB devices:

```bash
sudo cp config/udev/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo udevadm settle
```

Check predictable paths:

```bash
ls -l /dev/pimoroni_pico_2W /dev/pimoroni_pico_inventor \
  /dev/raspberry_pico /dev/rplidar /dev/dynamixel_u2d2 \
  /dev/rak_wireless_esp32s3 2>/dev/null
```

See [Hardware Setup](hardware-setup.md) for serial-number matching and
[Pi 4 Setup](../ros2/docs/PI_SETUP.md) for Docker-host and device-container
configuration.

## Choose firmware

**Zephyr is the primary firmware.** Use it for RAK3112 or Adafruit Feather
ESP32-S3 boards. Pico/FreeRTOS firmware is available for Pico W and Pico 2W.

```mermaid
flowchart TD
    SRC[Zephyr or Pico source]
    FWBUILD[Build firmware on host]
    FWIMG[UF2 or ESP32 firmware image]
    BOARD[Zephyr or Pico board]
    ROSIMG[Build ARM64 ROS 2 image]
    PI[Upload to Raspberry Pi]
    ROS[Start ROS 2 container]

    SRC --> FWBUILD --> FWIMG
    FWIMG -->|Host USB flash, or integrated Pi USB flash| BOARD

    HOST[Development host]
    HOST --> ROSIMG
    ROSIMG -->|Upload over SSH| PI
    PI --> ROS
    BOARD -->|micro-ROS UDP or serial| ROS
```

Native firmware and ROS 2 builds happen on the development host and are
separate from deploying the running robot. Normal Pi deployment uploads the
ARM64 ROS image and starts the Docker container. Integrated Zephyr deployment
adds firmware build and flash steps through the Pi USB connection.

### Zephyr (primary): RAK or Adafruit Feather

First complete [Zephyr 4.4 host setup](zephyr-firmware.md#development-host-environment-zephyr-440)
on the development host: Python 3.12+, the firmware venv, SDK 1.0.1 with the
ESP32-S3 compiler, and micro-ROS Python dependencies. `just zephyr-init`
does not install the environment or SDK.

Activate the environment in each terminal, then initialize and build:

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
just zephyr-init
python -m pip install "setuptools<80"
just zephyr app_sensor_node rak
just zephyr app_sensor_node feather
just zephyr app_microros_node rak
```

Flash the RAK micro-ROS firmware:

```bash
just zephyr-microros-rak
```

Override the device path when needed:

```bash
just zephyr-microros-rak /dev/ttyUSB0
```

For UDP firmware, set the Pi-reachable address and port in
`firmware/zephyr/app_microros_node/local.conf`, rebuild, and reflash:

```ini
CONFIG_MICROROS_AGENT_IP="<PI_IPV4_ADDRESS>"
CONFIG_MICROROS_AGENT_PORT="8888"
```

### Pico W / Pico 2W (alternative)

```bash
just pico pico_w
just pico pico2_w
just pico-all
just pico-test
```

Flash a running micro-ROS Pico:

```bash
source /opt/ros/humble/setup.bash
source ros2/install/setup.bash
python3 tools/pico_reboot_and_copy/pico_reboot_and_copy.py firmware/pico/build_pico2_w
```

For a fresh or inaccessible Pico, hold BOOTSEL while connecting USB and copy
the `.uf2` from `firmware/pico/build_<target>/` to the Pico mass-storage drive.

## Test ROS 2 on the development host

These steps do not start the robot hardware by themselves:

```bash
source /opt/ros/humble/setup.bash
just ros2-deps
just ros2
source ros2/install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

Do not use the robot bringup launch as a desktop smoke test unless the
desktop is physically attached to the robot devices and the transport/device
paths are valid.

## Deploy and run on the robot

Run deployment from `ros2/` on the development host. The `make` command builds
for ARM64, transfers the image, and starts Docker on the Pi:

```bash
make -C ros2 setup-buildx
make -C ros2 deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle
make -C ros2 logs PI=pi.local PI_USER=ubuntu
```

Use `ROBOT_MODEL=burger` for the Burger.

The Pi container starts `robot_base.launch.py` automatically. There is no need
to type a separate launch command on the Pi for the normal Docker deployment.

## Check the running robot

From the development host:

```bash
make -C ros2 shell PI=pi.local PI_USER=ubuntu
```

Inside the Pi container:

```bash
ros2 node list
ros2 topic list
timeout 15s ros2 topic echo --once --qos-reliability best_effort /odom
timeout 15s ros2 topic echo --once --qos-reliability best_effort /scan
```

## Container operations

From the development host:

```bash
make -C ros2 logs PI=pi.local PI_USER=ubuntu
make -C ros2 shell PI=pi.local PI_USER=ubuntu
make -C ros2 stop PI=pi.local PI_USER=ubuntu
make -C ros2 start PI=pi.local PI_USER=ubuntu
make -C ros2 restart PI=pi.local PI_USER=ubuntu
```

Directly on the Pi:

```bash
cd ~/astro-robot
docker compose -p astro -f docker-compose.yml logs -f ros
docker compose -p astro -f docker-compose.yml exec ros bash
docker compose -p astro -f docker-compose.yml stop ros
docker compose -p astro -f docker-compose.yml start ros
docker compose -p astro -f docker-compose.yml restart ros
docker compose -p astro -f docker-compose.yml ps -a
```

Inside the container, source ROS before querying nodes:

```bash
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 node list
ps -eo pid,ppid,stat,cmd | grep -E '[m]icro_ros_agent|[s]llidar_node|[a]stro_ros_odometry'
```

To restart the complete bringup after stopping or killing a node, use
`make -C ros2 restart` from the host or `docker compose ... restart ros` on
the Pi. Securing the wheels before this is mandatory for Dynamixel-equipped
robots.

If nodes or topics are missing, follow
[Robot Deployment Troubleshooting](../ros2/docs/TROUBLESHOOTING.md).

## Troubleshooting index

| Symptom | Check |
|---|---|
| Clone/build dependency is missing | Run `git submodule update --init --recursive`, then `just ros2-deps` or `just zephyr-init` |
| `/dev/rplidar`, Dynamixel, or Pico path is missing | Reinstall udev rules, identify the serial/VID/PID, and check `ls -l /dev/serial/by-id/` |
| Docker deployment fails | Verify SSH/Docker/Buildx; read [Pi 4 Setup](../ros2/docs/PI_SETUP.md) |
| Service is running but topics are missing | Enter the container and inspect nodes/topics/logs |
| UDP firmware never connects | Match `CONFIG_MICROROS_AGENT_IP`, `CONFIG_MICROROS_AGENT_PORT`, the Pi IP, and `MICROROS_UDP_PORT` |
| DYNAMIXEL motor is not safe or torque is active | Secure/lift the wheels before restarting; verify the U2D2 path and model |
| LiDAR has no `/scan` data | Confirm `/dev/rplidar`, `lidar_model:=a1|c1`, baud rate, and the launch log |
| Robot model is wrong | Set `ASTRO_ROBOT_MODEL` for direct launches or `ROBOT_MODEL` for Docker deployment |

## Canonical detailed setup guides

- [Robot Cheat Sheet](robot-cheat-sheet.md)
- [Build, Flash, and Use Astro](build-flash-use.md)
- [Pi 4 Setup](../ros2/docs/PI_SETUP.md)
- [Hardware Setup](hardware-setup.md)
- [Pi Deployment Troubleshooting](../ros2/docs/TROUBLESHOOTING.md)
- [Repository Tools](tools.md)

