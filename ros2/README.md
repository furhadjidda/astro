# ROS 2 development and Pi 4 deployment

The development host builds and deploys. The Raspberry Pi runs the prebuilt
ARM64 Docker image. **Do not run `make deploy` on the Pi.** Keep wheels secured
or lifted because the Dynamixel driver can enable motor torque.

For a first deployment, follow the repository's
[Getting started guide](../docs/01-getting-started.md) from prerequisites to
verification. This page provides detailed ROS 2 development and deployment
references.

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

Robot odometry TF is enabled by default. `PUBLISH_ODOM_TF=false` on `make
deploy` (including firmware deployment) disables it persistently in the
deployed launch; this leaves no odometry TF without another publisher. The Web
UI provides the same deployment setting. Before switching to visual odometry
or restoring wheel TF, follow the
[ownership procedure](../docs/slam.md#switch-odometry-tf-ownership).

## Host setup

Run this guide's commands from `astro/ros2/` on the development host unless a
section states otherwise.

### Ubuntu 24.04 host development environment

Jazzy is supported on Ubuntu 24.04, not the Ubuntu 22.04 host OS. Install
[Distrobox](https://distrobox.it/#installation) and a supported container
engine on the host. Check `distrobox version` and either `docker info` or
`podman info`, depending on the engine. From the cloned repository, run this
once:

```bash
cd /path/to/astro/ros2
bash scripts/setup-distrobox.sh
```

The script creates `astro-jazzy` from the official Ubuntu 24.04-based
`ros:jazzy-ros-base-noble` image, installs tools and ROS packages, imports the
repositories in `astro.repos`, and installs their rosdep dependencies. It
needs network access and container-engine access. Distrobox initialization and
package installation need privilege escalation; `sudo -A` requires a
configured askpass helper if the container does not provide passwordless sudo.
For another name, pass it as the script's only argument. The script refuses to
modify an existing container. If setup fails after creation, inspect the output
and finish the steps below in that container or remove it manually before
retrying.

To build the Astro workspace, enter the container from a fresh shell without a
Zephyr virtual environment or an older ROS overlay sourced. This build is
optional when using only standard ROS tools:

```bash
distrobox enter astro-jazzy
# Distrobox starts in the workspace directory used above.
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

The explicit Python path prevents a host or virtual-environment Python from
being selected instead of the distrobox's ROS-compatible system Python. The
script does not build the workspace. Keep Docker access available inside the
distrobox, or run image/deployment commands from the host.

#### Run RViz, rqt, PlotJuggler, and Foxglove in Distrobox

The setup uses the ROS Base image, which does not include the desktop tools.
For a new box, `scripts/setup-distrobox.sh` installs the tools below. For an
existing box, or if setup was interrupted, enter it from a graphical session
on the development host and install them once:

```bash
# On the development host:
distrobox list
distrobox enter astro-jazzy

# Inside astro-jazzy:
sudo -A apt-get update
sudo -A apt-get install -y ros-jazzy-rviz2 ros-jazzy-rqt \
  ros-jazzy-rqt-common-plugins ros-jazzy-plotjuggler-ros \
  ros-jazzy-foxglove-bridge ros-jazzy-rmw-cyclonedds-cpp
```

In each new Distrobox terminal, source ROS before running a tool:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
rviz2
```

Use another Distrobox terminal with the same environment for rqt, for example
`rqt` or `ros2 run rqt_graph rqt_graph`, or for PlotJuggler:

```bash
plotjuggler
```

If the Astro workspace has been built and you need its packages or message
types, also run
`source /path/to/astro/ros2/install/setup.bash` after sourcing Jazzy. Use
`exit` to leave the box; re-enter it with `distrobox enter astro-jazzy`.

The repository's robot bring-up already declares and the runtime image already
includes `foxglove_bridge`; enable it with `ENABLE_FOXGLOVE=true` when
deploying, then connect the Foxglove desktop or web application to
`ws://127.0.0.1:8765`. Foxglove Studio is not a ROS apt package and is
installed separately on the host. The bridge is the ROS-side package needed in
the Distrobox or robot container.

To see the robot's ROS graph, start its ROS container and use the same domain
and compatible middleware; the deployment defaults above use domain `10` and
Cyclone DDS. Confirm discovery with `ros2 node list` and `ros2 topic list`.
Robot topics and frames normally use the configured namespace, such as
`/robot1/scan` and `robot1/odom`; select an available fixed frame in RViz.

Distrobox normally shares the host's X11 or Wayland display. If a window does
not open, start from the host's graphical session and check its display access;
if RViz has OpenGL problems, try `LIBGL_ALWAYS_SOFTWARE=1 rviz2`. If the GUI
opens but topics are missing, check the domain, middleware, network discovery,
firewall and robot logs. No GUI is required for the CLI or robot deployment.

The packages installed to resolve the build failures in the original distrobox
were `ros-jazzy-micro-ros-msgs`, `ros-jazzy-turtlebot3-msgs`,
`ros-jazzy-diagnostic-updater`, and `ros-jazzy-librealsense2`. Apt also
installed `libegl1-mesa-dev`, `libglfw3`, and `libglfw3-dev` as dependencies
of the RealSense SDK. The setup script installs these ROS packages alongside
the other workspace dependencies. To use the repository's `just` recipes,
install a current version of [just](https://github.com/casey/just#installation)
separately; Ubuntu 24.04's packaged version is too old for this justfile.

For an existing distrobox, or to finish an interrupted setup, install the
packages and import the repositories:

```bash
cd /path/to/astro/ros2
sudo -A apt-get update
sudo -A apt-get install -y \
  build-essential cmake git libssl-dev libudev-dev libusb-1.0-0-dev \
  libyaml-dev python3-catkin-pkg python3-colcon-common-extensions \
  python3-rosdep python3-vcstool \
  ros-jazzy-depthai-ros-v3 ros-jazzy-diagnostic-updater \
  ros-jazzy-librealsense2 ros-jazzy-micro-ros-msgs \
  ros-jazzy-realsense2-camera ros-jazzy-turtlebot3-msgs \
  ros-jazzy-foxglove-bridge ros-jazzy-plotjuggler-ros \
  ros-jazzy-rqt ros-jazzy-rqt-common-plugins ros-jazzy-rviz2 \
  ros-jazzy-rmw-cyclonedds-cpp
vcs import --skip-existing . < astro.repos
git -C src/external/micro-ROS-Agent status -sb
```

Existing checkouts are not switched by `--skip-existing`. The agent must use
the `jazzy` branch: preserve any local changes, then run
`git -C src/external/micro-ROS-Agent fetch origin` and
`git -C src/external/micro-ROS-Agent switch jazzy`. If it was previously built
on Humble, remove only its generated `build/micro_ros_agent` and
`install/micro_ros_agent` directories before rebuilding. To finish dependency
installation:

```bash
# Only if /etc/ros/rosdep/sources.list.d/20-default.list is absent:
sudo -A rosdep init
rosdep update
source /opt/ros/jazzy/setup.bash
sudo -A env "ROS_HOME=${ROS_HOME:-$HOME/.ros}" \
  ROS_DISTRO=jazzy ROS_VERSION=2 ROS_PYTHON_VERSION=3 \
  rosdep install --from-paths src --ignore-src --rosdistro jazzy \
  --as-root apt:false -r -y
```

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
test -e ../firmware/zephyr/astro_mcu_software/local.conf || \
  cp ../firmware/zephyr/astro_mcu_software/local.conf.example \
     ../firmware/zephyr/astro_mcu_software/local.conf
```

Edit `firmware/zephyr/astro_mcu_software/local.conf` with the Pi IPv4 address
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
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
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
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle ROBOT_NAMESPACE=robot1
make logs PI=pi.local PI_USER=ubuntu
make shell PI=pi.local PI_USER=ubuntu
```

Choose the model and configure the actual drive as described in
[Robot models](../docs/robot-models.md); `burger` does not automatically
disable the Dynamixel driver. The container starts
`robot_base.launch.py` automatically with UDP micro-ROS on port `8888`.
`ROBOT_NAMESPACE` isolates each robot's topics and TF frames; use a different
namespace for every robot, such as `robot1` and `robot2`. For example:

```bash
make deploy PI=robot2.local PI_USER=ubuntu \
  ROBOT_MODEL=burger ROBOT_NAMESPACE=robot2
```

Robot-local topics then use names such as `/robot2/cmd_vel`, `/robot2/odom`,
and `/robot2/scan`.

To control a Waffle in the `robot2` namespace, open a robot shell with
`make shell` and run:

```bash
TURTLEBOT3_MODEL=waffle ros2 run astro_teleop teleop_keyboard --ros-args -r __ns:=/robot2
```

Use the robot's deployed namespace in place of `robot2`; without it, keyboard
teleoperation publishes to `/cmd_vel` instead of the robot's namespaced topic.
See the [teleoperation README](src/astro_teleop_twist_joy/README.md) for
controls and safety notes.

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

The RealSense D455 is also disabled by default in Docker deployment. The image
already includes its driver; enable the existing RGB feed (424x240 at 15 FPS,
depth and IMU disabled) on either robot model:

```bash
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle ENABLE_REALSENSE=true
# For Burger, use ROBOT_MODEL=burger instead.
```

`ENABLE_REALSENSE` works with `FLASH_FIRMWARE=1` and all overlay commands.
To enable aligned depth as well, add `REALSENSE_CAMERA_MODE=rgbd` (the default
is `rgb`). The mode is also forwarded with firmware and overlay deployments.
It is independent of `ENABLE_OAK`: leave OAK disabled for a D455-only deployment,
or enable both if both cameras are attached. Keep the flags consistent for
overlay operations and reinitialize existing baselines with `make overlay-init`.
Changing the checkbox or flag requires deployment, not just `make restart`.
In the WebUI, select **Deploy > RealSense camera > Enable RealSense D455**,
choose **RealSense camera mode**, then **Build & deploy**. Validate alignment,
TF, and stream rates on the robot before using RGB-D for mapping.

The image is built on the desktop and transferred to the Pi. The Pi does not
compile ROS 2 source packages.

### Foxglove bridge

The container includes `foxglove_bridge`; it is disabled by default. To start
it automatically with robot bring-up:

```bash
make deploy PI=pi.local PI_USER=ubuntu ENABLE_FOXGLOVE=true
```

The option also works with `FLASH_FIRMWARE=1` and overlay commands. Keep
`ENABLE_FOXGLOVE` consistent for overlay operations; reinitialize an existing
overlay baseline after changing it. Redeploy to change the setting; `make
restart` retains the existing container configuration.

The bridge listens on `127.0.0.1:8765` on the Pi (the container uses host
networking), not on the network. To connect Foxglove on your workstation,
keep this SSH tunnel open:

```bash
ssh -N -L 8765:127.0.0.1:8765 ubuntu@pi.local
```

Connect Foxglove to `ws://127.0.0.1:8765` on the workstation. Use a different
local port if `8765` is already in use. For native bring-up, install the
`foxglove_bridge` ROS package and pass `enable_foxglove:=true` to
`robot_base.launch.py`. Avoid running another bridge on the same address and
port.

## Software versions

Assign the Pi release version in [`VERSION`](VERSION) and the RAK release
version in [`../firmware/zephyr/astro_mcu_software/FIRMWARE_VERSION`](../firmware/zephyr/astro_mcu_software/FIRMWARE_VERSION).
Use `MAJOR.MINOR.PATCH`; the values are embedded when each artifact is built,
not changed automatically. Deploy the image and flash the firmware separately
or together as needed. The firmware publishes its running version on
`/<robot-namespace>/astro/firmware_version`; its existing build ID remains
available on `/<robot-namespace>/astro/firmware_build_id` for builds made by the
firmware deployment helper. See the [Fleet Console guide](../tools/astro_web/README.md)
for querying both versions and the one-board-per-namespace limitation.

## Flash the primary Zephyr firmware

On the development host, configure the Pi's reachable IP:

```ini
# firmware/zephyr/astro_mcu_software/local.conf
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
timeout 15s ros2 topic echo --once --qos-reliability best_effort /robot1/odom
timeout 15s ros2 topic echo --once --qos-reliability best_effort /robot1/scan
```

Replace `robot1` with the deployed namespace.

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

Compose sends SIGINT to the noninteractive ROS launch process and allows up to
30 seconds for shutdown before Docker forces the container to stop. ROS launch
also has its own escalation timeouts for individual processes. This gives nodes
an opportunity to release devices but does not power-cycle USB hardware or
guarantee recovery from a stuck camera.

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

Setup verifies the RealSense SDK against the deployed baseline, including
libraries installed under the architecture-specific ROS library directory
(for example, `lib/aarch64-linux-gnu/`). Missing libraries, broken symlinks,
or different SDK binaries stop setup with an explicit error.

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
