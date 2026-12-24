# Zephyr Firmware

Firmware for Zephyr RTOS-based boards (ESP32-S3, RAK Wireless, etc.) running micro-ROS.

## Applications

| App | Directory | Description |
|-----|-----------|-------------|
| `app_sensor_node` | `firmware/zephyr/examples/app_sensor_node/` | Combined sensor node (IMU, GNSS, display) for Zephyr boards |
| `astro_mcu_software` | `firmware/zephyr/astro_mcu_software/` | micro-ROS node for sensor data publishing |
| `app_bluetooth` | `firmware/zephyr/examples/app_bluetooth/` | BLE connectivity application |
| `app_sd_card_fs` | `firmware/zephyr/examples/app_sd_card_fs/` | SD card filesystem for data logging |
| `app_examples` | `firmware/zephyr/examples/app_examples/` | Example and test applications |

The micro-ROS node requests a 50 Hz publish rate for `iim42652_imu_raw` using
best-effort QoS. Subscribers must accept best-effort delivery. Acceleration
and angular velocity are in m/s² and rad/s in `iim42652_imu_frame`; mounting
transforms belong in TF/URDF. The requested rate can be affected by other
callbacks and storage I/O.

The IIM42652 driver's existing full-scale `sensor_attr_set` inputs are in g
for acceleration and degrees/s for gyro, rather than Zephyr's usual SI units.

## Supported Boards

| Board | Target | Overlay | Config |
|-------|--------|---------|--------|
| Adafruit Feather ESP32-S3 | `adafruit_feather_esp32s3/esp32s3/procpu` | `boards/adafruit_feather_s3.overlay` | `boards/adafruit_feather_s3.conf` |
| RAK3112 (ESP32-S3) | `rak3112/esp32s3/procpu` | `boards/rak_wireless_rak3312.overlay` | `boards/rak_wireless_rak3312.conf` |
| ESP32-S3 DevKitC | `esp32s3_devkitc/esp32s3/procpu` | `boards/esp32s3_devkitc.overlay` | `boards/esp32_s3.conf` |
| Pimoroni Pico Plus 2 | `pico_plus2/rp2350b/m33` | `boards/pimoroni_pico_plus_2w.overlay` | `boards/pimoroni_pico_plus_2w.conf` |

For the RAK `astro_mcu_software`, the overlay and config instead use the
`rak_wireless_rak3312_<model>` basename, with `<model>` set to `waffle`
(the default) or `burger`. Other RAK apps continue using the generic files in
the table.

## Prerequisites

### Development host environment (Zephyr 4.4.0)

Complete this **before** `just zephyr-init`. Run Astro commands from the
repository root on the development host, not on the Pi.

| Component | Required setup |
|---|---|
| Zephyr | `v4.4.0`, pinned in [west/west.yml](../firmware/zephyr/west/west.yml) |
| Python | 3.12 or newer; use 3.12 for the environment below |
| Python environment | `~/.venvs/zephyr-4.4` |
| SDK | Zephyr SDK **1.0.1**, the repository's verified build baseline |
| Target compiler | `xtensa-espressif_esp32s3_zephyr-elf` for RAK and Feather |
| Host tools | CMake 3.20.5+, Ninja, Make, Git, devicetree compiler |

The steps below cover an **Ubuntu x86-64 development host**. For other hosts,
use the [Zephyr 4.4 host installation guide](https://docs.zephyrproject.org/4.4.0/develop/getting_started/index.html)
and select the matching SDK archive. Do not reuse the old Python 3.10 / SDK
0.17.4 environment from the Zephyr 4.3 baseline.

#### 1. Install host dependencies

```bash
sudo apt update
sudo apt install --no-install-recommends \
  git cmake ninja-build gperf ccache dfu-util device-tree-compiler \
  curl wget python3-dev python3-venv python3-tk \
  xz-utils unzip file make gcc gcc-multilib g++-multilib \
  libsdl2-dev libmagic1
```

Also install [just](https://github.com/casey/just#installation). Check the
available host tools with `just --version`, `cmake --version`, and
`dtc --version`.

#### 2. Create a Python 3.12 virtual environment

**Ubuntu 24.04 (Python 3.12 provided by the OS):**

```bash
python3.12 -m venv "$HOME/.venvs/zephyr-4.4"
```

**Ubuntu 22.04 (default Python 3.10 is too old):** use a managed Python 3.12
without replacing the system Python. This follows the `uv` approach used by
the [CI image](../docker/dockerfile):

```bash
python3 -m venv "$HOME/.venvs/zephyr-bootstrap"
"$HOME/.venvs/zephyr-bootstrap/bin/python" -m pip install uv
"$HOME/.venvs/zephyr-bootstrap/bin/uv" python install 3.12
"$HOME/.venvs/zephyr-bootstrap/bin/uv" venv --python 3.12 --seed \
  "$HOME/.venvs/zephyr-4.4"
```

For either option, activate and install the firmware build tools:

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
python -m pip install --upgrade pip
python -m pip install "west==1.5.0" colcon-common-extensions \
  catkin_pkg "empy==3.3.4" "setuptools<80"
python --version
west --version
```

`catkin_pkg`, Colcon, and the Empy 3.x pin are needed by the bundled
micro-ROS **Jazzy** build, in addition to Zephyr's own Python requirements.

#### 3. Install SDK 1.0.1 and the ESP32-S3 compiler

Run once on the development host. The archive and checksum match the
repository's CI image. The download/extraction runs in a subshell, leaving
your current repository directory unchanged.

```bash
(
  set -e
  cd "$HOME"
  curl -fL \
    https://github.com/zephyrproject-rtos/sdk-ng/releases/download/v1.0.1/zephyr-sdk-1.0.1_linux-x86_64_minimal.tar.xz \
    -o zephyr-sdk-1.0.1_linux-x86_64_minimal.tar.xz
  echo "ca9bc0ff66fafca1dac9d592a36d953cf16d096a9d09b1c0357f021cf9f6a7eb  zephyr-sdk-1.0.1_linux-x86_64_minimal.tar.xz" \
    | sha256sum --check - &&
    tar -xJf zephyr-sdk-1.0.1_linux-x86_64_minimal.tar.xz
) &&
bash "$HOME/zephyr-sdk-1.0.1/setup.sh" \
  -t xtensa-espressif_esp32s3_zephyr-elf -h -c
```

`-t` installs the target compiler, `-h` installs SDK host tools, and `-c`
registers the SDK with CMake. The SDK layout places GNU compilers under
`gnu/`; this is not the old SDK 0.17 layout.

#### 4. Activate, initialize, and verify

In **every new firmware terminal**, activate the environment and select the
SDK before building:

Use a separate terminal for native ROS 2 development so the firmware's
Python 3.12 venv does not replace the Python environment used by host ROS 2.

```bash
source "$HOME/.venvs/zephyr-4.4/bin/activate"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$HOME/zephyr-sdk-1.0.1"
```

From the repository root:

```bash
just zephyr-init
python -m pip install "setuptools<80"
west --version
git -C firmware/zephyr/zephyr describe --tags --exact-match
test -x "$ZEPHYR_SDK_INSTALL_DIR/gnu/xtensa-espressif_esp32s3_zephyr-elf/bin/xtensa-espressif_esp32s3_zephyr-elf-gcc"
```

Expect Python 3.12+, a Zephyr checkout tagged `v4.4.0`, and a successful
compiler-path check. The post-init setuptools pin matches CI and protects
micro-ROS Jazzy compatibility after Zephyr installs its requirements.

**What `just zephyr-init` does:** initializes Astro's West workspace from its
manifest, fetches modules on a fresh workspace, installs Python requirements
into the **active** environment, and fetches `hal_espressif` binary blobs.
It does **not** install Python, create/activate a venv, or install the SDK.
Do not initialize a separate upstream `zephyrproject` workspace for Astro.

For an existing workspace after a manifest/version change, explicitly update
projects; the recipe only runs `west update` when creating `.west`:

```bash
(cd firmware/zephyr && west update --narrow)
just zephyr-init
python -m pip install "setuptools<80"
```

### Private robot network configuration

Before the first build, create the private local configuration:

```bash
test -e firmware/zephyr/astro_mcu_software/local.conf || \
  cp firmware/zephyr/astro_mcu_software/local.conf.example \
     firmware/zephyr/astro_mcu_software/local.conf
```

Edit `astro_mcu_software/local.conf` and set:

```ini
CONFIG_MICROROS_AGENT_IP="<PI_IPV4_ADDRESS>"
CONFIG_MICROROS_AGENT_PORT="8888"
CONFIG_MICROROS_WIFI_SSID="<WIFI_SSID>"
CONFIG_MICROROS_WIFI_PASSWORD="<WIFI_PASSWORD>"
```

This file is git-ignored. Rebuild and reflash after changing it.

The [workspace README](../firmware/zephyr/README.md) retains the older
Zephyr 4.3 baseline for rollback only.

## Building

Run these commands from the repository root. The `just` recipes provide Astro's board target, overlay, configuration, and sysbuild options.

### Initial workspace setup

```bash
just zephyr-init
```

### Build for a board

```bash
# RAK3112
just zephyr app_sensor_node rak

# Adafruit Feather ESP32-S3
just zephyr app_sensor_node feather

# RAK micro-ROS app: default waffle, or explicitly select burger.
just zephyr astro_mcu_software rak
ROBOT_MODEL=burger just zephyr astro_mcu_software rak
```

The recipes use pristine build directories when switching boards. Micro-ROS
dependencies and generated files are contained in the application build directory.
The RAK micro-ROS recipe selects both model-specific files using `ROBOT_MODEL`.
The matching files currently have identical contents and can be customized
independently. Other apps continue using their board-specific files.

### Flashing

```bash
# Build and flash the RAK micro-ROS application.
just zephyr-microros-rak
ROBOT_MODEL=burger just zephyr-microros-rak /dev/ttyUSB0

# Flash an existing local RAK micro-ROS build from the Zephyr workspace.
cd firmware/zephyr
west flash --esp-device /dev/rak_wireless_esp32s3 --build-dir build/astro_mcu_software/
```

The manual command flashes the existing build; it does not rebuild it. Run it
with the Zephyr environment active and the board connected to the development
host. `/dev/rak_wireless_esp32s3` is a local device symlink: verify it exists
with `ls -l /dev/rak_wireless_esp32s3`, or substitute the actual device path.
The repository's RAK udev rules use different names; see
[Hardware Setup](hardware-setup.md).

See [Build, Flash, and Use Astro](build-flash-use.md) for supported recipe arguments and clean-build guidance.

## Debugging ESP32-S3 via JTAG

Terminal 1 — start OpenOCD:
```bash
openocd -f board/esp32s3-builtin.cfg
```

Terminal 2 — start GDB:
```bash
"$ZEPHYR_SDK_INSTALL_DIR/gnu/xtensa-espressif_esp32s3_zephyr-elf/bin/xtensa-espressif_esp32s3_zephyr-elf-gdb"
(gdb) target extended-remote :3333
```

## Custom Modules

`firmware/zephyr/astro_custom_modules/` contains Astro-specific Zephyr modules:

- `drivers/gnss/` — GNSS driver
- `drivers/sensors/bno055/` — Bosch BNO055 driver
- `drivers/sensors/iim42652/` — TDK IIM-42652 driver used by RAK12033
- `libraries/micro_ros/` — micro-ROS Zephyr integration

## References

Project structure adapted from [micro-ROS Zephyr module](https://github.com/micro-ROS/micro_ros_zephyr_module).
