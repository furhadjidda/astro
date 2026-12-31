#!/usr/bin/env bash
set -euo pipefail

remote_dir="$1"
export IMAGE="$2"
flasher_image="$3"
build_id="$4"
export ROS_DOMAIN_ID="$5" RMW_IMPLEMENTATION="$6" ASTRO_ROBOT_MODEL="$7"
export MICROROS_TRANSPORT=udp MICROROS_UDP_PORT="$8"
device="$9"
export ENABLE_OAK="${10}" OAK_CAMERA_MODE="${11}"
export ASTRO_ROBOT_NAMESPACE="${12}"
export ENABLE_FOXGLOVE="${13}"
export ENABLE_REALSENSE="${14}"
export REALSENSE_CAMERA_MODE="${15}"
export PUBLISH_ODOM_TF="${16:-true}"
compose_file="$remote_dir/docker-compose.yml"
staged_compose="$remote_dir/docker-compose.$build_id.yml"
validation_override="$remote_dir/docker-compose.$build_id.validation.yml"
compose=(docker compose --project-name astro --file "$compose_file")

exec 9>"$HOME/.astro-deploy.lock"
flock -n 9 || { echo "Another Astro deployment is running." >&2; exit 1; }

[[ -c "$device" ]] || { echo "Firmware device not found: $device" >&2; exit 1; }
device="$(readlink -f "$device")"
[[ "$device" == /dev/* && -c "$device" ]] || { echo "Invalid firmware device." >&2; exit 1; }
[[ "$(docker run --rm --network none "$flasher_image" --check)" == "$build_id" ]] || {
    echo "Firmware bundle validation failed." >&2; exit 1;
}

if [[ -f "$compose_file" ]]; then
    "${compose[@]}" stop ros
elif [[ -n "$(docker ps -aq --filter label=com.docker.compose.project=astro --filter label=com.docker.compose.service=ros)" ]]; then
    echo "An Astro ROS container exists but its Compose file is missing; stop it manually before flashing." >&2
    exit 1
fi

failed() {
    status=$?
    echo "Firmware deployment failed. The robot service is stopped; inspect logs and recover before retrying." >&2
    if [[ -f "$compose_file" ]]; then
        "${compose[@]}" logs --no-color --tail=100 ros >&2 || echo "Could not retrieve robot service logs." >&2
        "${compose[@]}" stop ros || echo "Could not stop the robot service; stop it manually." >&2
    fi
    return "$status"
}
trap failed EXIT
trap 'exit 1' HUP INT TERM

docker run --rm --network none --read-only --tmpfs /tmp \
    --cap-drop ALL --security-opt no-new-privileges \
    --device "$device:$device" --env FIRMWARE_DEVICE="$device" \
    "$flasher_image" --flash

mv "$staged_compose" "$compose_file"
printf 'services:\n  ros:\n    restart: "no"\n' > "$validation_override"
validation_compose=("${compose[@]}" --file "$validation_override")
"${validation_compose[@]}" up -d
container="$("${validation_compose[@]}" ps -q ros)"
[[ -n "$container" ]] || { echo "ROS container did not start." >&2; false; }
docker exec "$container" bash -c '
    set -e
    source /opt/ros/jazzy/setup.bash
    source /ws/install/setup.bash
    timeout 200 python3 /usr/local/lib/astro/check_firmware_health.py "$1"
' _ "$build_id"
docker update --restart unless-stopped "$container" >/dev/null
rm "$validation_override"
trap - EXIT HUP INT TERM
echo "Firmware $build_id is running and publishing through micro-ROS."
