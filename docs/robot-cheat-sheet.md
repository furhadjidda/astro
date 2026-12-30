# Astro Robot Cheat Sheet

Fast command reference for the development host, Raspberry Pi, Docker
container, ROS 2, Zephyr firmware, and Pico firmware.

> **Safety:** Lift or secure the wheels before starting, stopping, or restarting
> the robot container. Dynamixel torque can be enabled during bringup.

## Where should I run it?

```mermaid
flowchart LR
    H[🟦 Development host]
    P[🟩 Raspberry Pi]
    C[🟨 ROS 2 container]
    Z[🟥 Zephyr or Pico board]

    H -->|Build and SSH deploy| P
    H -->|USB flash| Z
    P -->|Starts Docker service| C
    Z -->|micro-ROS| C

    classDef host fill:#dbeafe,stroke:#2563eb,color:#1e3a8a
    classDef pi fill:#dcfce7,stroke:#16a34a,color:#14532d
    classDef ros fill:#fef3c7,stroke:#d97706,color:#78350f
    classDef board fill:#fee2e2,stroke:#dc2626,color:#7f1d1d
    class H host
    class P pi
    class C ros
    class Z board
```

| Color | Environment | What runs here |
|---|---|---|
| 🟦 | Development host | Clone, edit, native build/test, ARM64 build, SSH deploy, firmware build |
| 🟩 | Raspberry Pi host | Docker, udev, USB devices, Compose file |
| 🟨 | Pi Docker container | Robot ROS 2 nodes and bringup |
| 🟥 | Zephyr/Pico board | Real-time firmware and micro-ROS |

Set these shell variables on the development host:

```bash
PI_HOST=pi.local
PI_USER=ubuntu
REMOTE_DIR=astro-robot
ROBOT_MODEL=waffle
```

## 🟦 First clone and local setup

Run on the development host:

```bash
git clone git@github.com:furhadjidda/astro.git
cd astro
git submodule update --init --recursive
```

Create the private Zephyr configuration:

```bash
test -e firmware/zephyr/astro_mcu_software/local.conf || \
  cp firmware/zephyr/astro_mcu_software/local.conf.example \
     firmware/zephyr/astro_mcu_software/local.conf
```

Edit `firmware/zephyr/astro_mcu_software/local.conf`:

```ini
CONFIG_MICROROS_AGENT_IP="<PI_IPV4_REACHABLE_FROM_BOARD>"
CONFIG_MICROROS_AGENT_PORT="8888"
CONFIG_MICROROS_WIFI_SSID="<WIFI_SSID>"
CONFIG_MICROROS_WIFI_PASSWORD="<WIFI_PASSWORD>"
```

Confirm it is ignored and never commit it:

```bash
git check-ignore -v firmware/zephyr/astro_mcu_software/local.conf
```

Before installing udev rules, inspect hardware serial numbers:

```bash
ls -l /dev/serial/by-id/
udevadm info --name=/dev/ttyACM0 --attribute-walk | grep -i "ATTRS{serial}"
udevadm info --name=/dev/ttyUSB0 --attribute-walk |
  grep -Ei "ATTRS{idVendor}|ATTRS{idProduct}|ATTRS{serial}"
```

## 🟦 Zephyr firmware (primary)

**One-time host installation:** follow
[Zephyr 4.4 setup](zephyr-firmware.md#development-host-environment-zephyr-440)
for Python 3.12, the venv, SDK 1.0.1, ESP32-S3 compiler, and micro-ROS
dependencies. `just zephyr-init` does not install these.

**Every new firmware terminal:**

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
```

Run from the repository root:

```bash
just zephyr-init
python -m pip install "setuptools<80"
just zephyr astro_mcu_software rak
just zephyr app_sensor_node rak
just zephyr app_sensor_node feather
just zephyr-examples rak
just zephyr-all
```

Flash RAK directly from the development host:

```bash
just zephyr-microros-rak
just zephyr-microros-rak /dev/ttyUSB0
```

Build the firmware image and flash through the Pi:

The default venv/SDK paths above match integrated deployment. The Pi does
not need a Zephyr build environment.

```bash
cd ros2
make deploy PI="$PI_HOST" PI_USER="$PI_USER" \
  ROBOT_MODEL="$ROBOT_MODEL" FLASH_FIRMWARE=1
```

## 🟦 Pico firmware (alternative)

```bash
just pico pico_w
just pico pico2_w
just pico-all
just pico-test
```

Hold BOOTSEL, connect the Pico, and copy:

```text
firmware/pico/build_pico_w/*.uf2
firmware/pico/build_pico2_w/*.uf2
```

For a running micro-ROS Pico:

```bash
source /opt/ros/jazzy/setup.bash
source ros2/install/setup.bash
python3 tools/pico_reboot_and_copy/pico_reboot_and_copy.py \
  firmware/pico/build_pico2_w
```

## 🟦 Native ROS 2 build and test

```bash
source /opt/ros/jazzy/setup.bash
just ros2-deps
just ros2
source ros2/install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

Do not use the full robot bringup on a desktop that is not physically attached
to the required robot devices.

## 🟦 Deploy the ARM64 robot container

Run from `ros2/`:

```bash
cd ros2
make setup-buildx
make deploy PI="$PI_HOST" PI_USER="$PI_USER" \
  ROBOT_MODEL=waffle
make deploy PI="$PI_HOST" PI_USER="$PI_USER" \
  ROBOT_MODEL=burger
```

Waffle and Burger cannot both be active at once. Choose the model matching the
hardware.

Follow deployment or open a container shell:

```bash
make logs PI="$PI_HOST" PI_USER="$PI_USER"
make shell PI="$PI_HOST" PI_USER="$PI_USER"
```

Package overlay workflow:

```bash
make overlay-init PI="$PI_HOST" PI_USER="$PI_USER"
make overlay-deploy PI="$PI_HOST" PI_USER="$PI_USER" \
  PACKAGE=robot_bringup
make overlay-reset PI="$PI_HOST" PI_USER="$PI_USER"
```

Use a full `make deploy` for package dependencies, interfaces, Dockerfile,
or Compose changes.

## 🟩 Pi host Docker commands

Connect to the Pi:

```bash
ssh "$PI_USER@$PI_HOST"
cd ~/"$REMOTE_DIR"
docker compose -p astro -f docker-compose.yml ps -a
docker compose -p astro -f docker-compose.yml logs -f ros
docker compose -p astro -f docker-compose.yml logs --tail=200 ros
docker compose -p astro -f docker-compose.yml exec ros bash
```

Start and stop the robot service:

```bash
docker compose -p astro -f docker-compose.yml stop ros
docker compose -p astro -f docker-compose.yml start ros
docker compose -p astro -f docker-compose.yml restart ros
docker compose -p astro -f docker-compose.yml ps -a
```

Check Docker and host devices:

```bash
docker info
docker compose version
uname -m
ls -l /dev/dynamixel /dev/dynamixel_u2d2 /dev/rplidar \
  /dev/rak_19001_esp32s3 /dev/ttyACM0
ls -l /dev/serial/by-id/
df -h
ip -4 -br addr
```

## 🟦 Container control from the host

Run from `ros2/`:

```bash
make logs PI="$PI_HOST" PI_USER="$PI_USER"
make shell PI="$PI_HOST" PI_USER="$PI_USER"
make stop PI="$PI_HOST" PI_USER="$PI_USER"
make start PI="$PI_HOST" PI_USER="$PI_USER"
make restart PI="$PI_HOST" PI_USER="$PI_USER"
```

Or use SSH directly:

```bash
ssh "$PI_USER@$PI_HOST" \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml ps -a'
ssh "$PI_USER@$PI_HOST" \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml logs --tail=200 ros'
ssh "$PI_USER@$PI_HOST" \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml exec ros bash'
```

## 🟨 ROS 2 inside the container

Every interactive shell must source ROS and the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
```

Inspect nodes, topics, processes, and TF:

```bash
ros2 node list
ros2 topic list
ros2 topic list -t
ros2 topic info -v /robot1/odom
ros2 topic info -v /robot1/scan
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo robot1/odom robot1/base_link
ps -eo pid,ppid,stat,cmd |
  grep -E '[m]icro_ros_agent|[s]llidar_node|[a]stro_ros_odometry|[r]obot_state_publisher'
```

Read live data:

```bash
timeout 15s ros2 topic echo --once \
  --qos-reliability best_effort /robot1/odom
timeout 15s ros2 topic echo --once \
  --qos-reliability best_effort /robot1/scan
```

## 🟨 Common robot operations

```bash
ros2 launch robot_bringup robot_base.launch.py \
  enable_lidar:=true \
  enable_microros:=true \
  enable_realsense:=false \
  enable_dynamixel:=true

ros2 launch astro_slam astro_slam.launch.py robot_namespace:=robot1
ros2 launch astro_navigation2 navigation2.launch.py
ros2 run astro_teleop teleop_keyboard
```

The Docker container starts `robot_base.launch.py` automatically. Do not launch
a duplicate bringup while the container service is already running.
Replace `robot1` with the deployed namespace. For Foxglove setup, see
[Foxglove](foxglove.md).
For Cartographer inputs, frame requirements, and the standalone launch option,
see the [SLAM guide](slam.md).

## 🟥 Stop or restart individual nodes

Find and kill one process inside the container:

```bash
ros2 node list
ps -eo pid,ppid,stat,cmd |
  grep -E '[m]icro_ros_agent|[s]llidar_node|[a]stro_ros_odometry'
kill <PID>
ros2 node list
```

Killing a child process does not make the launch automatically restart it.
For a full deterministic restart:

```bash
exit
make restart PI="$PI_HOST" PI_USER="$PI_USER"
```

## 🟧 First-response troubleshooting

| Symptom | Commands |
|---|---|
| Container missing or stopped | `make restart` or `docker compose ... ps -a` |
| No node output | `make logs`; enter shell; `ros2 node list` |
| No `/odom` | Check `/odom` QoS, Dynamixel process, U2D2 path, and logs |
| No `/scan` | Check `/dev/rplidar`, lidar model, baud mode, and node log |
| Host cannot discover Pi | Match `ROS_DOMAIN_ID=10` and middleware; check network/firewall |
| Zephyr cannot connect | Verify Pi IP, UDP port `8888`, Wi-Fi, and local firmware config |
| Device path missing | Inspect `/dev/serial/by-id/`; reload udev rules and reconnect |
| Disk/full image transfer | `df -h`; inspect Docker disk usage before removing anything |

## 🟪 Cleanup

Run build cleanup from the repository root:

```bash
just clean-pico
just clean-zephyr
just clean-zephyr-microros
just clean-ros2
just clean-ros2-pi4
just clean
```

Use `just clean-zephyr-all` for board/sysbuild configuration changes, then
rerun `just zephyr-init` if the West workspace was removed.
