#!/usr/bin/env bash
set -euo pipefail

remote_dir="$1"
export IMAGE="$2" ROS_DOMAIN_ID="$3" RMW_IMPLEMENTATION="$4" ASTRO_ROBOT_MODEL="$5"
export MICROROS_TRANSPORT="$6" MICROROS_UDP_PORT="$7"
export ASTRO_ROBOT_NAMESPACE="${13}"
expected_image="$8"
expected_compose="$9"
mode="${10}"
export ENABLE_OAK="${11}" OAK_CAMERA_MODE="${12}"
export ENABLE_FOXGLOVE="${14}"
export ENABLE_REALSENSE="${15}"
export REALSENSE_CAMERA_MODE="${16}"
export PUBLISH_ODOM_TF="${17:-true}"
compose=(docker compose --project-name astro --file "$remote_dir/docker-compose.yml")

exec 9>"$HOME/.astro-deploy.lock"
flock -n 9 || { echo "Another Astro deployment is running." >&2; exit 1; }
[[ "$(docker image inspect "$IMAGE" --format '{{.Id}}')" == "$expected_image" &&
   "$(sha256sum "$remote_dir/docker-compose.yml" | cut -d ' ' -f1)" == "$expected_compose" ]] || {
    echo "Pi image or Compose file changed during overlay deployment." >&2; exit 1;
}
container="$("${compose[@]}" ps -aq ros)"
if [[ -n "$container" ]]; then
    [[ "$(docker inspect "$container" --format '{{.Image}}')" == "$expected_image" ]] || {
        echo "Pi service changed during overlay deployment." >&2; exit 1;
    }
elif [[ "$mode" != reset ]]; then
    echo "Pi service disappeared during overlay deployment." >&2
    exit 1
fi

case "$mode" in
    deploy)
        "${compose[@]}" --file "$remote_dir/docker-compose.overlay.next.yml" up -d
        mv "$remote_dir/docker-compose.overlay.next.yml" "$remote_dir/docker-compose.overlay.yml"
        ;;
    reset) "${compose[@]}" up -d ;;
    *) echo "Invalid overlay operation." >&2; exit 1 ;;
esac
