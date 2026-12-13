#!/usr/bin/env bash
set -euo pipefail

scratch="${1:?Pass an empty scratch directory}"
[[ -d "$scratch" && -z "$(ls -A "$scratch")" ]] || {
    echo "Scratch directory must be empty." >&2
    exit 1
}
scratch="$(cd "$scratch" && pwd)"
module="$(cd "$(dirname "$0")/.." && pwd)"
build="$scratch/build"
mkdir -p "$scratch/bin" "$build/micro_ros_src"
cat > "$scratch/bin/git" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
if [[ "$1" == clone && "$2" == -b ]]; then
    mkdir -p "$5"
    case "$5" in
        src/ros2_tracing) mkdir -p "$5/test_tracetools" "$5/lttngpy";;
        src/rosidl) mkdir -p "$5/rosidl_typesupport_introspection_cpp";;
        src/rclc) mkdir -p "$5/rclc_examples";;
        src/common_interfaces) mkdir -p "$5/actionlib_msgs" "$5/std_srvs";;
        src/rcl) mkdir -p "$5/rcl_yaml_param_parser";;
        src/rcl_logging) mkdir -p "$5/rcl_logging_spdlog";;
        src/rcl_interfaces) mkdir -p "$5/test_msgs";;
    esac
elif [[ "$1" == -C && "$3" == apply ]]; then
    :
else
    echo "Unexpected git command: $*" >&2
    exit 1
fi
EOF
cat > "$scratch/bin/colcon" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
for value in "${AMENT_PREFIX_PATH:-}" "${CMAKE_PREFIX_PATH:-}" "${COLCON_PREFIX_PATH:-}" \
    "${PYTHONPATH:-}" "${LD_LIBRARY_PATH:-}" "${PKG_CONFIG_PATH:-}"; do
    [[ "$value" != *"/ros-host"* && "$value" != *"/ros-overlay"* ]] || {
        echo "Host ROS environment leaked into colcon." >&2
        exit 1
    }
done
[[ ":$PATH:" != *":/ros-host/bin:"* && ":$PATH:" != *":/ros-overlay/bin:"* ]] || {
    echo "Host ROS bin leaked into PATH" >&2; exit 1;
}
[[ ":$PATH:" == *":$MOCK_BIN:"* ]] || { echo "Build tool path was removed" >&2; exit 1; }
if [[ "$PWD" == */micro_ros_dev ]]; then
    [[ -z "${RMW_IMPLEMENTATION:-}" ]] || { echo "Host middleware leaked into development build" >&2; exit 1; }
    mkdir -p install
    printf 'export AMENT_PREFIX_PATH=/micro-ros-dev\n' > install/local_setup.sh
else
    [[ "${RMW_IMPLEMENTATION:-}" == rmw_microxrcedds ]] || {
        echo "Firmware middleware was not selected." >&2; exit 1;
    }
    [[ "${AMENT_PREFIX_PATH:-}" == /micro-ros-dev ]] || {
        echo "The micro-ROS development environment was not sourced." >&2
        exit 1
    }
    mkdir -p install
fi
EOF
chmod +x "$scratch/bin/git" "$scratch/bin/colcon"
export MOCK_BIN="$scratch/bin"
export PATH="$MOCK_BIN:/ros-host/bin:/ros-overlay/bin:$PATH"
export AMENT_PREFIX_PATH=/ros-host:/ros-overlay CMAKE_PREFIX_PATH=/ros-host COLCON_PREFIX_PATH=/ros-overlay
export PYTHONPATH=/ros-host LD_LIBRARY_PATH=/ros-host PKG_CONFIG_PATH=/ros-host
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

make -f "$module/libmicroros.mk" COMPONENT_PATH="$module" BUILD_DIR="$build" \
    "$build/micro_ros_dev/install"
make -f "$module/libmicroros.mk" COMPONENT_PATH="$module" BUILD_DIR="$build" \
    "$build/micro_ros_src/.sources-ready"
make -f "$module/libmicroros.mk" COMPONENT_PATH="$module" BUILD_DIR="$build" \
    -o configure_colcon_meta -o configure_toolchain -o "$build/micro_ros_dev/install" \
    -o "$build/micro_ros_src/.sources-ready" "$build/micro_ros_src/install"
echo "micro-ROS build environment test passed."
