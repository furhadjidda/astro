# Build, Flash, and Use Astro

There are two environments. Build and test on the development host, then flash
firmware and deploy ROS 2 for the robot.

```mermaid
flowchart TD
    HOST[Development host]
    ROSIMG[Build ARM64 ROS 2 image]
    PI[Raspberry Pi]
    ROS[ROS 2 Docker container]
    BOARD[Zephyr or Pico board]

    HOST --> ROSIMG
    ROSIMG -->|Upload image over SSH| PI
    PI --> ROS

    ZEP[Optional: build Zephyr firmware image]
    HOST --> ZEP
    ZEP -->|Integrated deployment only: upload flasher image| PI
    PI -->|Flash through Pi USB| BOARD
    BOARD -->|micro-ROS| ROS
```

The diagrams show two deployment options. Native builds and tests happen on
the development host. Normal `make deploy` builds and uploads only the ARM64
ROS image, then starts Docker on the Pi.

`make deploy ... FLASH_FIRMWARE=1` is the integrated Zephyr path:

1. Build the ARM64 ROS image on the host.
2. Build and package the Zephyr firmware and flasher image on the host.
3. Transfer both images to the Pi.
4. Stop the existing ROS container.
5. Flash the board through the Pi USB connection.
6. Start ROS again and verify the firmware build ID over micro-ROS.

Before the first firmware build, create the ignored local Zephyr
configuration:

```bash
test -e firmware/zephyr/astro_mcu_software/local.conf || \
  cp firmware/zephyr/astro_mcu_software/local.conf.example \
     firmware/zephyr/astro_mcu_software/local.conf
```

Set the Pi IPv4 address reachable by the board, UDP port `8888`, Wi-Fi SSID,
and Wi-Fi password in `firmware/zephyr/astro_mcu_software/local.conf`:

```ini
CONFIG_MICROROS_AGENT_IP="<PI_IPV4_ADDRESS>"
CONFIG_MICROROS_AGENT_PORT="8888"
CONFIG_MICROROS_WIFI_SSID="<WIFI_SSID>"
CONFIG_MICROROS_WIFI_PASSWORD="<WIFI_PASSWORD>"
```

Verify the file is git-ignored:

```bash
git check-ignore -v firmware/zephyr/astro_mcu_software/local.conf
```

Run repository commands from the repository root unless stated otherwise.

## Development host: build and test

### Zephyr firmware (primary)

**First install the [Zephyr 4.4 host environment](zephyr-firmware.md#development-host-environment-zephyr-440):**
Python 3.12+, a dedicated venv, SDK 1.0.1, and the ESP32-S3 Xtensa compiler.
`just zephyr-init` alone does not install these prerequisites.

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
just zephyr-init
python -m pip install "setuptools<80"
just zephyr astro_mcu_software rak
just zephyr app_sensor_node feather
just zephyr-examples rak
```

| Board alias | Target |
|---|---|
| `rak` | RAK3112 ESP32-S3 |
| `feather` | Adafruit Feather ESP32-S3 |

Configure the Pi's reachable IP before building UDP firmware:

```ini
# firmware/zephyr/astro_mcu_software/local.conf
CONFIG_MICROROS_AGENT_IP="<PI_IPV4_ADDRESS>"
CONFIG_MICROROS_AGENT_PORT="8888"
```

### Pico firmware (alternative)

```bash
just pico pico_w
just pico pico2_w
just pico-all
just pico-test
```

### ROS 2 workspace

```bash
source /opt/ros/jazzy/setup.bash
just ros2-deps
just ros2
source ros2/install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

This is a native host build. The full robot bringup depends on USB devices and
micro-ROS transport, so it should not be used as a desktop smoke test unless
the desktop is directly attached to those devices.

Hardware-independent package launches can be tested on the host. Test a
package with the corresponding sensor/camera launch only while that hardware
is attached.

## Robot: flash and deploy

### 1. Prepare the Pi

The Pi needs a 64-bit OS, Docker, Compose, SSH, and udev rules. Complete
[Pi 4 Setup](../ros2/docs/PI_SETUP.md). Secure or lift the wheels before
deploying or restarting the robot.

### 2. Flash Zephyr firmware

Normal USB workflow from the development host:

```bash
just zephyr-microros-rak
```

Override the device path when needed:

```bash
just zephyr-microros-rak /dev/ttyUSB0
```

For another completed Zephyr build:

```bash
cd firmware/zephyr
west flash --esp-device /dev/<device-symlink> --build-dir build/<app>
```

### 3. Deploy ROS 2 from the development host

```bash
cd ros2
make setup-buildx
make build-dependencies BUILDER=default
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle BUILDER=default
```

Build the dependency image once, or pull the published image as described in
[ROS 2 development](../ros2/README.md#build-and-test-on-the-host). The ARM64
image is built on the host and transferred over SSH. The Pi does not compile
the workspace. For Burger and non-Dynamixel drives, check
[Robot models](robot-models.md) before deploying.

To build Zephyr and flash through the Pi USB port:

```bash
make deploy PI=pi.local PI_USER=ubuntu FLASH_FIRMWARE=1
```

### 4. The robot starts automatically

The Docker service starts `robot_base.launch.py` on the Pi. Do not run a
separate direct robot bringup command on the desktop unless the desktop owns
the devices and firmware.

Normal container defaults:

| Setting | Default |
|---|---|
| Robot model | Waffle |
| micro-ROS transport | UDP |
| UDP port | `8888` |
| LiDAR model | C1 |

## Verify the deployed robot

From the development host:

```bash
make -C ros2 logs PI=pi.local PI_USER=ubuntu
make -C ros2 shell PI=pi.local PI_USER=ubuntu
```

Inside the Pi container:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 node list
ros2 topic list
timeout 15s ros2 topic echo --once --qos-reliability best_effort /robot1/odom
timeout 15s ros2 topic echo --once --qos-reliability best_effort /robot1/scan
```

Replace `robot1` with the configured namespace.

## Container access and control

### Development host

```bash
make -C ros2 logs PI=pi.local PI_USER=ubuntu
make -C ros2 shell PI=pi.local PI_USER=ubuntu
make -C ros2 stop PI=pi.local PI_USER=ubuntu
make -C ros2 start PI=pi.local PI_USER=ubuntu
make -C ros2 restart PI=pi.local PI_USER=ubuntu
```

### Pi host

```bash
cd ~/astro-robot
docker compose -p astro -f docker-compose.yml logs -f ros
docker compose -p astro -f docker-compose.yml exec ros bash
docker compose -p astro -f docker-compose.yml stop ros
docker compose -p astro -f docker-compose.yml start ros
docker compose -p astro -f docker-compose.yml restart ros
docker compose -p astro -f docker-compose.yml ps -a
```

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 node list
ps -eo pid,ppid,stat,cmd | grep -E '[m]icro_ros_agent|[s]llidar_node|[a]stro_ros_odometry'
```

Container logs contain the ROS bringup and node output:

```bash
docker compose -p astro -f docker-compose.yml logs --tail=200 ros
```

After `kill <PID>`, restart the container for a complete, predictable
bringup. The container is not a node supervisor and does not automatically
replace an arbitrary killed child node.

## Flash Pico firmware

Hold BOOTSEL while connecting the board, then copy the `.uf2` file from
`firmware/pico/build_<target>/` to the Pico drive.

For a running micro-ROS Pico:

```bash
source /opt/ros/jazzy/setup.bash
source ros2/install/setup.bash
python3 tools/pico_reboot_and_copy/pico_reboot_and_copy.py firmware/pico/build_pico2_w
```

## Troubleshooting

| Symptom | Check |
|---|---|
| Zephyr cannot find boards/modules | Run `just zephyr-init`; verify the SDK and `west` environment |
| Firmware never connects | Pi IP, UDP port, local firmware config, Wi-Fi, and firewall |
| Pi deployment fails | SSH, Docker, Buildx, disk space, and `aarch64` architecture |
| `/odom` or `/scan` is missing | Container logs, nodes, topic QoS, firmware, and udev symlinks |
| Desktop bringup cannot find devices | Deploy and run on the Pi instead |
| Dynamixel moves unexpectedly | Secure/lift wheels and verify `ROBOT_MODEL` |

Detailed checks are in
[Pi Deployment Troubleshooting](../ros2/docs/TROUBLESHOOTING.md).

## Clean build outputs

```bash
just clean-pico
just clean-zephyr
just clean-zephyr-microros
just clean-ros2
just clean-ros2-pi4
just clean
```
