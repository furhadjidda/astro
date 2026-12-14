# ROS 2 development and Pi 4 deployment

The development host builds and deploys. The Raspberry Pi runs the prebuilt
ARM64 Docker image. **Do not run `make deploy` on the Pi.** Keep wheels secured
or lifted because the Dynamixel driver can enable motor torque.

## Workflow

```mermaid
flowchart TD
    HOST[Development host]
    ROSIMG[Build ARM64 ROS 2 image]
    PI[Raspberry Pi]
    ROS[Start ROS 2 container]
    ZEP[Zephyr board]

    HOST --> ROSIMG
    ROSIMG -->|Ship image over SSH| PI
    PI --> ROS

    FIRMWARE[Optional: build Zephyr firmware image]
    HOST --> FIRMWARE
    FIRMWARE -->|Ship flasher image over SSH| PI
    PI -->|Flash through mapped Pi USB device| ZEP
    ZEP -->|micro-ROS UDP| ROS
```

Native ROS 2 builds and tests are performed on the development host. They do
not install or start ROS 2 on the Pi. Normal `make deploy` builds the ARM64
ROS image, transfers it to the Pi, and starts the Docker container.

With `FLASH_FIRMWARE=1`, the host additionally builds the Zephyr application
and ARM64 flasher image, transfers both images to the Pi, stops the existing
ROS service, flashes the board through the Pi USB device, starts ROS again,
and checks the firmware build ID over micro-ROS.

## Host setup

Run this guide's commands from `astro/ros2/` on the development host unless a
section states otherwise.

### Ubuntu 24.04 host development environment

Jazzy is supported on Ubuntu 24.04, not the Ubuntu 22.04 host OS. Use a
Ubuntu 24.04 distrobox for interactive ROS development while keeping Docker
and Buildx on the host for ARM64 image builds:

```bash
distrobox create --name astro-jazzy --image ubuntu:24.04
distrobox enter astro-jazzy
sudo apt update
sudo apt install -y curl git build-essential python3-vcstool python3-rosdep \
  python3-colcon-common-extensions just
```

Install ROS 2 Jazzy in the distrobox using the
[official Ubuntu 24.04 instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
then build from the repository with `source /opt/ros/jazzy/setup.bash`.
Keep Docker access available inside the distrobox, or run image/deployment
commands from the Ubuntu 22.04 host shell.

### Zephyr 4.4 firmware build environment

**`just zephyr-init` is not a complete host installation.** First follow
[Zephyr host setup](../docs/zephyr-firmware.md#development-host-environment-zephyr-440)
to install Python **3.12+**, create `~/.venvs/zephyr-4.4`, and install
**Zephyr SDK 1.0.1** with its ESP32-S3 Xtensa compiler and host tools.
The setup also installs West, Colcon, `catkin_pkg`, `empy==3.3.4`, and the
Jazzy-compatible setuptools version.

After that one-time installation, run in each new firmware terminal:

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
just zephyr-init
python -m pip install "setuptools<80"
```

The recipe downloads Astro's pinned `v4.4.0` workspace on first use, installs
Python requirements into the active venv, and fetches Espressif blobs. It
does not create the venv or install the SDK. For an older checkout, see the
explicit workspace update instructions in the host setup guide.

### Configure the firmware network

Before building the primary Zephyr firmware, create the ignored local network
configuration:

```bash
test -e ../firmware/zephyr/app_microros_node/local.conf || \
  cp ../firmware/zephyr/app_microros_node/local.conf.example \
     ../firmware/zephyr/app_microros_node/local.conf
```

Edit `firmware/zephyr/app_microros_node/local.conf` with the Pi IPv4 address
reachable from the board, UDP port `8888`, Wi-Fi SSID, and Wi-Fi password.
The file is git-ignored; never commit it or include it in a shared log.

Find the Pi address with `ip -4 -br addr` while connected to the Pi. Rebuild
and reflash firmware after changing these values.

Install Docker with Buildx and confirm that the host can reach the Pi:

```bash
make setup-buildx
ssh ubuntu@pi.local 'uname -m && docker info && docker compose version'
```

The Pi architecture must be `aarch64`. Complete [Pi setup](docs/PI_SETUP.md)
before deploying hardware.

## Build and test on the host

Native ROS 2 build: use a separate terminal **without the Zephyr venv
activated**, keeping the host ROS 2 installation's Python environment.

```bash
source /opt/ros/jazzy/setup.bash
just ros2-deps
just ros2
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

Build the Pi image, without starting the robot:

```bash
make build
```

The image uses a reusable dependency image containing the compiled micro-ROS
Agent and external ROS packages. Build that image locally the first time, or
pull the published GHCR image used by CI:

```bash
make build-dependencies \
  BUILDER=default \
  BUILD_JOBS=4 \
  PARALLEL_WORKERS=4
make build BUILDER=default
```

The Makefile derives the GHCR owner from the Git remote and sets the default
dependency image to
`ghcr.io/<owner>/astro:jazzy-arm64-dependencies`. Therefore, once the image
has been published, the normal build command is simply:

```bash
docker pull ghcr.io/<owner>/astro:jazzy-arm64-dependencies
make build
```

`BUILDER=default` is needed when consuming a locally loaded image with
Docker's default Buildx driver. The CI workflow uses its setup-buildx
container builder and consumes the published GHCR image.

To publish a locally built dependency image:

```bash
docker login ghcr.io
make publish-dependencies BUILDER=default
```

The published tag is the same one used by CI. Do not use `make clean` to
remove it; that target removes only the final application image. Rebuild and
republish the dependency image when
[Dockerfile.dependencies](Dockerfile.dependencies), `astro.repos`, the ROS
distribution, system dependencies, or external repository versions change:

```bash
make publish-dependencies \
  BUILDER=default \
  BUILD_JOBS=4 \
  PARALLEL_WORKERS=4
```

For ordinary changes under `src/`, use only:

```bash
make build
make deploy PI=pi.local PI_USER=ubuntu
```

The `main` branch CI workflow also rebuilds and publishes the dependency image
before building the application image. Pull requests consume the published
dependency image and do not rebuild the external workspace.

To remove generated native ROS 2 artifacts and the local Docker image before
rebuilding:

```bash
make clean
make build
```

`make clean` removes `build/`, `install/`, and `log/` from the native workspace.
It does not remove Docker BuildKit's shared cache. To force Docker to rebuild
all image layers, including external dependencies, also run:

```bash
make clean clean-docker-cache
make build
```

`clean-docker-cache` removes all unused BuildKit cache for the selected Docker
builder, which can affect other Docker projects on the host.

To test hardware-independent launch arguments and nodes, source the native
workspace and use `ros2 launch` only for packages that do not require robot
devices. Running `robot_base.launch.py` on the host will fail or remain
inactive if its USB devices and micro-ROS transport are unavailable. Use the
package-specific smoke tests for cameras or sensors only when that hardware is
connected.

## Deploy to the Pi

Run these commands from `ros2/` on the development host:

```bash
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle
make logs PI=pi.local PI_USER=ubuntu
make shell PI=pi.local PI_USER=ubuntu
```

Use `ROBOT_MODEL=burger` for the DC-motor robot. The container starts
`robot_base.launch.py` automatically with UDP micro-ROS on port `8888`.

The OAK-D Lite is disabled by default. To include it in the deployed service:

```bash
make deploy PI=pi.local PI_USER=ubuntu ENABLE_OAK=true OAK_CAMERA_MODE=rgb
```

Use `OAK_CAMERA_MODE=rgbd` for RGB plus stereo depth and point clouds. The
same variables work with `FLASH_FIRMWARE=1`. Keep them consistent for later
deployments and overlay commands; `make restart` alone does not change the
running service's launch arguments. Changing the mode requires a deployment
or service recreation. Existing overlay baselines must be reinitialized after
changing Compose or these camera settings.

The image is built on the desktop and transferred to the Pi. The Pi does not
compile ROS 2 source packages.

## Flash the primary Zephyr firmware

On the development host, configure the Pi's reachable IP:

```ini
# firmware/zephyr/app_microros_node/local.conf
CONFIG_MICROROS_AGENT_IP="<PI_IPV4_ADDRESS>"
CONFIG_MICROROS_AGENT_PORT="8888"
```

Build and flash the RAK board:

```bash
just zephyr-microros-rak
```

The complete firmware deployment can build Zephyr and flash through the Pi:

```bash
make deploy PI=pi.local PI_USER=ubuntu FLASH_FIRMWARE=1
```

This target activates `~/.venvs/zephyr-4.4` and uses
`~/zephyr-sdk-1.0.1`; both must already exist and `just zephyr-init` must have
completed. For different installation paths:

```bash
make deploy PI=pi.local PI_USER=ubuntu FLASH_FIRMWARE=1 \
  ZEPHYR_VENV="$HOME/my-zephyr-venv" \
  ZEPHYR_SDK_INSTALL_DIR="$HOME/my-zephyr-sdk"
```

The Pi needs Docker and the USB device, **not** a Python firmware venv or
Zephyr SDK. Firmware compilation happens on the development host.

See [micro-ROS troubleshooting](docs/TROUBLESHOOTING.md) if the firmware cannot
reach the agent.

## Verify the robot

Open a shell in the Pi container:

```bash
make shell PI=pi.local PI_USER=ubuntu
```

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 node list
ros2 topic list
timeout 15s ros2 topic echo --once --qos-reliability best_effort /odom
timeout 15s ros2 topic echo --once --qos-reliability best_effort /scan
```

For detailed deployment checks, use
[Pi deployment troubleshooting](docs/TROUBLESHOOTING.md).

## Access the Docker container

### From the development host

Open an interactive shell in the running container:

```bash
make shell PI=pi.local PI_USER=ubuntu
```

This runs `docker compose exec ros bash` on the Pi.

From a normal shell without the Make target:

```bash
ssh ubuntu@pi.local \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml exec ros bash'
```

### Directly on the Pi

Connect to the Pi, then run:

```bash
cd ~/astro-robot
docker compose -p astro -f docker-compose.yml exec ros bash
```

Inside the container, source ROS before using ROS 2 commands:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 node list
ros2 topic list
```

## View container and node logs

### From the development host

Follow the ROS service log:

```bash
make logs PI=pi.local PI_USER=ubuntu
```

Press Ctrl+C to stop following logs. This does not stop the container or robot.

Print the latest 200 lines without following:

```bash
ssh ubuntu@pi.local \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml logs --tail=200 ros'
```

### Directly on the Pi

```bash
cd ~/astro-robot
docker compose -p astro -f docker-compose.yml logs -f ros
docker compose -p astro -f docker-compose.yml logs --tail=200 ros
docker compose -p astro -f docker-compose.yml ps -a
```

Node output is emitted by the `ros2 launch robot_bringup` process and appears
in the container's combined Docker log. The micro-ROS agent, lidar, Dynamixel,
camera, TF, and bringup-launch output are therefore all visible in `make logs`
or `docker compose logs ros`.

## Start, stop, and restart the container

Secure or lift the wheels before starting or restarting because Dynamixel
torque may be enabled during bringup.

### From the development host

```bash
make stop PI=pi.local PI_USER=ubuntu
make start PI=pi.local PI_USER=ubuntu
make restart PI=pi.local PI_USER=ubuntu
```

The direct Compose equivalents are:

```bash
ssh ubuntu@pi.local \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml stop ros'
ssh ubuntu@pi.local \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml start ros'
ssh ubuntu@pi.local \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml restart ros'
```

### Directly on the Pi

```bash
cd ~/astro-robot
docker compose -p astro -f docker-compose.yml stop ros
docker compose -p astro -f docker-compose.yml start ros
docker compose -p astro -f docker-compose.yml restart ros
docker compose -p astro -f docker-compose.yml ps -a
```

`stop ros` stops only the ROS container. It does not reflash firmware or stop
the Pi itself. `start ros` runs the container's existing entrypoint/bringup.
`restart ros` stops and starts the same container, which restarts the complete
ROS bringup graph.

## Kill or restart an individual ROS 2 node

Use the container shell to inspect processes:

```bash
make shell PI=pi.local PI_USER=ubuntu
```

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 node list
ps -eo pid,ppid,stat,cmd | grep -E '[m]icro_ros_agent|[s]llidar_node|[a]stro_ros_odometry|[r]obot_state_publisher'
```

To stop one node, identify its exact PID and kill that process:

```bash
kill <PID>
```

Verify removal:

```bash
ros2 node list
```

The Docker container's launch process does not automatically restart an
arbitrary killed child node. Restart the complete container for a normal,
deterministic bringup:

```bash
exit
make restart PI=pi.local PI_USER=ubuntu
```

To restart only a node that you intentionally stopped, run that package's
matching executable in a sourced container shell. Example for the micro-ROS
agent:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

Use serial transport instead if the firmware is serial-connected:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/<device>
```

Do not start an extra copy of a node while the original launch is still
running. If a node is no longer running, re-run only the matching package
launch or restart the container.

## Fast package iterations

Use overlays only after a full baseline deployment:

```bash
make overlay-init PI=pi.local PI_USER=ubuntu
make overlay-deploy PI=pi.local PI_USER=ubuntu PACKAGE=robot_bringup
make overlay-reset PI=pi.local PI_USER=ubuntu
```

Use a full `make deploy` for dependency, manifest, interface, Dockerfile, or
Compose changes.

## Commands

Run from `ros2/` on the development host:

| Task | Command |
|---|---|
| Set up ARM64 emulation | `make setup-buildx` |
| Build dependency image | `make build-dependencies` |
| Publish dependency image | `make publish-dependencies BUILDER=default` |
| Build ARM64 image | `make build` |
| Deploy to Pi | `make deploy PI=pi.local PI_USER=ubuntu` |
| Follow logs | `make logs PI=pi.local PI_USER=ubuntu` |
| Open Pi container shell | `make shell PI=pi.local PI_USER=ubuntu` |
| Stop ROS container | `make stop PI=pi.local PI_USER=ubuntu` |
| Start ROS container | `make start PI=pi.local PI_USER=ubuntu` |
| Restart complete ROS bringup | `make restart PI=pi.local PI_USER=ubuntu` |
| Build package overlay | `make overlay-deploy PI=pi.local PI_USER=ubuntu PACKAGE=<package>` |
| Reset package overlay | `make overlay-reset PI=pi.local PI_USER=ubuntu` |
