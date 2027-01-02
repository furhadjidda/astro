# Getting started

Run commands on the **development host**, from the repository root, unless
stated otherwise. Secure or lift the robot's wheels before deploying, flashing,
restarting or testing motion.

This is the first-time setup path. Complete the host and Pi prerequisites once,
then repeat only the firmware or deployment steps when you make changes.

```mermaid
flowchart LR
    HOST[Prepare host and Pi] --> CHECKOUT[Clone Astro and submodules]
    CHECKOUT --> FW[Configure and flash firmware]
    FW --> DEPLOY[Build and deploy ROS 2]
    DEPLOY --> VERIFY[Verify topics and devices]
```

## 1. Prepare the host and Pi

1. Prepare a 64-bit Raspberry Pi with Docker, Compose, SSH and device rules:
   [Pi setup](../ros2/docs/PI_SETUP.md). Confirm SSH access from the host.
2. Install Git, `make`, Docker Buildx and [just](https://github.com/casey/just#installation).
   For native ROS development, use the [Jazzy host setup](../ros2/README.md#host-setup).
3. Clone the repository:

   ```bash
   git clone https://github.com/furhadjidda/astro.git
   cd astro
   git submodule update --init --recursive
   ```

4. Choose `burger` or `waffle`, a namespace, the actual motor controller and
   sensors. The model name alone does not configure arbitrary hardware; see
   [Robot models and builds](robot-models.md).

For RViz, rqt and other Jazzy tools on the host, follow the
[Distrobox GUI setup](../ros2/README.md#run-rviz-and-rqt-in-distrobox).

The ROS 2 Distrobox is optional for building and deploying the robot. The
Zephyr host environment is needed only for Zephyr firmware builds; its full
one-time installation is in the [Zephyr guide](zephyr-firmware.md).

## 2. Configure and flash firmware

For the primary RAK Zephyr path, complete the
[Zephyr host setup](zephyr-firmware.md#development-host-environment-zephyr-440).
It includes the SDK and Python environment; `just zephyr-init` does not install
them. Copy the private network configuration only if it does not exist:

```bash
test -e firmware/zephyr/astro_mcu_software/local.conf || \
  cp firmware/zephyr/astro_mcu_software/local.conf.example \
     firmware/zephyr/astro_mcu_software/local.conf
```

Edit `local.conf` with the Pi's reachable IPv4 address, matching UDP port
(normally `8888`), and Wi-Fi credentials. The file is ignored by Git; do not
commit or share it. These values are compiled into the firmware.

On the host with the RAK connected by USB:

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
just zephyr-init
python -m pip install "setuptools<80"
ROBOT_MODEL=waffle ASTRO_ROBOT_NAMESPACE=robot1 just zephyr-microros-rak
```

Replace `waffle` and `robot1` to match the deployment. The command builds and
flashes; pass the actual USB device path as an argument if the default
`/dev/rak_19001_esp32s3` is unavailable. Rebuild and reflash when the model,
namespace or network configuration changes. See [Hardware setup](hardware-setup.md)
for persistent USB names. For an alternative controller, see
[Pico firmware](pico-firmware.md) or [Zephyr firmware](zephyr-firmware.md).
To flash an existing local RAK build without rebuilding, see the
[manual flash command](zephyr-firmware.md#flashing).

## 3. Deploy ROS 2

On the development host, replacing the host and user with your Pi's values:

```bash
make -C ros2 setup-buildx
make -C ros2 build-dependencies BUILDER=default
make -C ros2 deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle ROBOT_NAMESPACE=robot1 BUILDER=default
make -C ros2 logs PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle ROBOT_NAMESPACE=robot1
```

The dependency-image build is a one-time step unless its inputs change.
Alternatively pull the published image; see
[ROS 2 development](../ros2/README.md#build-and-test-on-the-host).
The host builds the ARM64 image and transfers it over SSH. Docker starts the
robot bringup on the Pi; do not launch a second copy. Use `ROBOT_MODEL=burger`
only after checking the drive configuration described in
[Robot models](robot-models.md). To build and flash the RAK through a USB port
on the Pi as part of deployment, add `FLASH_FIRMWARE=1` and set
`FIRMWARE_DEVICE` to the Pi's device path; see
[Build, flash and use](build-flash-use.md).

Alternatively use the [web console](../tools/astro_web/README.md); the CLI
does not depend on it.

## 4. Verify

From the development host, enter the running container:

```bash
make -C ros2 shell PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle ROBOT_NAMESPACE=robot1
```

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 node list
ros2 topic list -t
timeout 15s ros2 topic echo --once --qos-reliability best_effort /robot1/odom
timeout 15s ros2 topic echo --once --qos-reliability best_effort /robot1/scan
```

Use your namespace instead of `robot1`. Available topics depend on the
connected hardware and enabled nodes. For diagnostics see
[Troubleshooting](../ros2/docs/TROUBLESHOOTING.md). For visualization and
optional teleoperation, see [Foxglove](foxglove.md).
