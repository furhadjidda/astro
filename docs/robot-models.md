# Robot models and build flow

## What is built where?

```mermaid
flowchart TD
    SRC[ROS packages in ros2/src] --> IMG[Host: Docker Buildx ARM64 image<br/>rosdep and colcon]
    IMG -->|SSH transfer| PI[Pi: Docker Compose]
    PI --> RUN[robot_base.launch.py]
    FW[Zephyr app and model overlay] --> WEST[Host: west / SDK compiler]
    WEST --> BIN[Firmware image]
    BIN -->|USB flash on host or Pi| MCU[RAK board]
    MCU -->|micro-ROS| RUN
```

`make -C ros2 deploy` builds and sends the ROS image. With
`FLASH_FIRMWARE=1`, it also builds a firmware/flasher image, stops ROS, flashes
through the Pi's USB port, then restarts and checks firmware. A native
`just ros2` build is separate and does not deploy. Pico builds produce UF2
files; see [Pico firmware](pico-firmware.md).

## Select an existing model

| Choice | Burger | Waffle |
|---|---|---|
| Model key | `burger` | `waffle` (default) |
| URDF | [burger.urdf](../ros2/src/astro_robot_description/urdf/burger.urdf) | [waffle.urdf](../ros2/src/astro_robot_description/urdf/waffle.urdf) |
| Dynamixel parameters | [burger.yaml](../ros2/src/astro_dynamixel_odomtery/param/burger.yaml) | [waffle.yaml](../ros2/src/astro_dynamixel_odomtery/param/waffle.yaml) |
| Navigation parameters | [burger.yaml](../ros2/src/astro_navigation/param/burger.yaml) | [waffle.yaml](../ros2/src/astro_navigation/param/waffle.yaml) |
| RAK firmware | [burger overlay](../firmware/zephyr/astro_mcu_software/boards/rak_wireless_rak3312_burger.overlay) and `.conf` | [waffle overlay](../firmware/zephyr/astro_mcu_software/boards/rak_wireless_rak3312_waffle.overlay) and `.conf` |

These are configuration profiles, not hardware detection. In particular,
`robot_base.launch.py` defaults to enabling the Dynamixel driver for **both**
models; choosing Burger does not automatically select a Pico DC drive or
disable Dynamixel. Verify the actual drive, controller and `cmd_vel`/odometry
sources before running. For a DC-drive configuration, disable Dynamixel in
bringup and configure the appropriate Pico firmware and devices; selecting
`burger` alone is not sufficient.

The Pico differential-drive application currently subscribes to global
`/cmd_vel` and publishes `/odom_raw`, rather than the namespaced
`/robot1/cmd_vel` and `/robot1/odom` expected by the standard bringup. See
[differential_drive.cpp](../firmware/pico/pico_differential_drive_node/differential_drive.cpp).
A DC-drive integration must adapt those topic names and the odometry
pipeline/frames; it is not a drop-in deployment profile.

Use the same model and namespace for firmware and ROS:

```bash
# Host, with the Zephyr environment active; builds and flashes via host USB.
ROBOT_MODEL=burger ASTRO_ROBOT_NAMESPACE=robot1 just zephyr-microros-rak /dev/ttyUSB0

# Host; builds and deploys the ROS container using the locally built dependency image.
make -C ros2 deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=burger ROBOT_NAMESPACE=robot1 BUILDER=default
```

For an integrated flash, use `FLASH_FIRMWARE=1` and the Pi's
`FIRMWARE_DEVICE`; this builds the firmware with the selected model and
namespace. A standalone direct ROS launch instead reads `ASTRO_ROBOT_MODEL`
and `ASTRO_ROBOT_NAMESPACE` from its environment. A separate navigation
launch needs the appropriate model too. Namespace and model are independent:
use distinct namespaces for multiple robots and match each board to its ROS
bringup. Confirm actual topic names with `ros2 topic list`.

## Adapt hardware or add a model

1. **Geometry and frames:** adjust the chosen URDF and sensor transforms in
   [robot_base.launch.py](../ros2/src/robot_bringup/launch/robot_base.launch.py).
   Measure the physical sensor mounts and wheel geometry.
2. **Drive and navigation:** adjust the selected drive and navigation YAML
   files above. For Dynamixel, `wheels.radius` and `wheels.separation` are
   startup parameters; the motor IDs, port and other hardware settings are
   fixed in [node_main.cpp](../ros2/src/astro_dynamixel_odomtery/src/node_main.cpp).
   Match the hardware or change and rebuild the driver. Other entries in the
   drive YAML are not consumed by that node. See
   [Dynamixel parameters](../ros2/src/astro_dynamixel_odomtery/README.md).
3. **Sensors and devices:** update [udev rules](hardware-setup.md), launch
   arguments, camera configuration and RAK model overlay/`.conf` as needed.
   The direct launch accepts `lidar_model:=a1` or `c1`. Compose reads
   `LIDAR_MODEL` (default `c1`), but the current Makefile does **not** forward
   it to remote Compose. For an A1, change the command argument in
   [docker-compose.yml](../ros2/docker-compose.yml) from
   `lidar_model:=${LIDAR_MODEL:-c1}` to `lidar_model:=a1` before deploying,
   or update the deployment path to forward the variable. Adding
   `LIDAR_MODEL=a1` to `make deploy` alone is not sufficient. For a DC drive,
   add `enable_dynamixel:=false` to that Compose command and complete the
   topic/odometry integration described above.
4. **Network and identity:** update the ignored firmware `local.conf`, select
   the Pi's reachable IP and port, and use the same namespace on both sides.
5. **Rebuild and validate:** rebuild/reflash firmware after firmware, model,
   namespace or network changes; rebuild/redeploy the ROS image after source,
   URDF or image changes. With wheels lifted, inspect logs, transforms and
   topic data before a low-speed motion test.

Adding a third model name requires code changes: the Makefile, RAK build
recipe, and bringup launch currently validate only `burger` and `waffle`.
Extend those checks and any other model-specific launch/configuration
selection, add matching URDF/YAML and firmware board files, and test the full
build and hardware path. Renaming or copying a URDF alone is insufficient.

For full launch options see [robot_bringup](../ros2/src/robot_bringup/README.md);
for development and troubleshooting see [ROS 2 development](../ros2/README.md).
