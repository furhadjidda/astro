#!/usr/bin/env bash
set -euo pipefail

publisher=
cleanup() {
    if [[ -n "$publisher" ]]; then
        kill "$publisher" 2>/dev/null || true
        wait "$publisher" 2>/dev/null || true
    fi
}
trap cleanup EXIT

check_delivery() {
    local writer="$1" reader="$2"
    echo "Checking $writer -> $reader"
    RMW_IMPLEMENTATION="$writer" ros2 topic pub -r 4 /astro_rmw_smoke \
        std_msgs/msg/String '{data: astro}' &
    publisher=$!
    RMW_IMPLEMENTATION="$reader" timeout 30s ros2 topic echo --once \
        /astro_rmw_smoke std_msgs/msg/String | grep 'data: astro'
    cleanup
    publisher=
}

check_delivery rmw_cyclonedds_cpp rmw_cyclonedds_cpp
check_delivery rmw_fastrtps_cpp rmw_cyclonedds_cpp
check_delivery rmw_cyclonedds_cpp rmw_fastrtps_cpp
