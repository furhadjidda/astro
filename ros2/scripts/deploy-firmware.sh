#!/usr/bin/env bash
set -euo pipefail

: "${PI:?Set PI}" "${IMAGE:?Set IMAGE}" "${REMOTE_DIR:?Set REMOTE_DIR}"
: "${ROS_DOMAIN_ID:?Set ROS_DOMAIN_ID}" "${RMW_IMPLEMENTATION:?Set RMW_IMPLEMENTATION}" "${ROBOT_MODEL:?Set ROBOT_MODEL}"
: "${ROBOT_NAMESPACE:?Set ROBOT_NAMESPACE}"
: "${MICROROS_UDP_PORT:?Set MICROROS_UDP_PORT}" "${FIRMWARE_DEVICE:?Set FIRMWARE_DEVICE}"
: "${ENABLE_OAK:?Set ENABLE_OAK}" "${OAK_CAMERA_MODE:?Set OAK_CAMERA_MODE}"
: "${ENABLE_FOXGLOVE:?Set ENABLE_FOXGLOVE}"
: "${ENABLE_REALSENSE:?Set ENABLE_REALSENSE}"
: "${REALSENSE_CAMERA_MODE:?Set REALSENSE_CAMERA_MODE}"
: "${PUBLISH_ODOM_TF:?Set PUBLISH_ODOM_TF}"

[[ "$ROS_DOMAIN_ID" == 10 ]] || { echo "RAK firmware uses ROS domain 10." >&2; exit 1; }
[[ "$PI" =~ ^[a-zA-Z0-9._@:-]+$ && "$PI_USER" =~ ^[a-zA-Z0-9._-]*$ &&
   "$REMOTE_DIR" =~ ^[a-zA-Z0-9._/-]+$ && "$IMAGE" =~ ^[a-zA-Z0-9._:/-]+$ &&
   "$RMW_IMPLEMENTATION" =~ ^[a-zA-Z0-9_]+$ && "$FIRMWARE_DEVICE" =~ ^/dev/[a-zA-Z0-9._/-]+$ &&
   "$MICROROS_UDP_PORT" =~ ^[0-9]+$ && "$ROBOT_NAMESPACE" =~ ^[a-zA-Z][a-zA-Z0-9_]*$ ]] || { echo "Invalid deployment argument." >&2; exit 1; }
case "$REMOTE_DIR" in
    /*|*..*) echo "REMOTE_DIR must be a simple path relative to the SSH home directory." >&2; exit 1 ;;
esac
[[ "$ENABLE_OAK" == true || "$ENABLE_OAK" == false ]] || { echo "ENABLE_OAK must be true or false." >&2; exit 1; }
[[ "$ENABLE_REALSENSE" == true || "$ENABLE_REALSENSE" == false ]] || { echo "ENABLE_REALSENSE must be true or false." >&2; exit 1; }
[[ "$ENABLE_FOXGLOVE" == true || "$ENABLE_FOXGLOVE" == false ]] || { echo "ENABLE_FOXGLOVE must be true or false." >&2; exit 1; }
[[ "$PUBLISH_ODOM_TF" == true || "$PUBLISH_ODOM_TF" == false ]] || { echo "PUBLISH_ODOM_TF must be true or false." >&2; exit 1; }
[[ "$OAK_CAMERA_MODE" == rgb || "$OAK_CAMERA_MODE" == rgbd ]] || { echo "OAK_CAMERA_MODE must be rgb or rgbd." >&2; exit 1; }
[[ "$REALSENSE_CAMERA_MODE" == rgb || "$REALSENSE_CAMERA_MODE" == rgbd ]] || { echo "REALSENSE_CAMERA_MODE must be rgb or rgbd." >&2; exit 1; }

build_id="$(python3 -c 'import uuid; print(uuid.uuid4().hex)')"
flasher_image="astro-firmware-flasher:$build_id"
release_image="astro-firmware-release:$build_id"
target="${PI_USER:+$PI_USER@}$PI"

make build IMAGE="$IMAGE" BUILD_JOBS="$BUILD_JOBS" PARALLEL_WORKERS="$PARALLEL_WORKERS"
ROBOT_MODEL="$ROBOT_MODEL" python3 firmware-flasher/build.py --build-id "$build_id" --image "$flasher_image" \
    --udp-port "$MICROROS_UDP_PORT" --namespace "$ROBOT_NAMESPACE"
docker tag "$IMAGE" "$release_image"
docker save "$release_image" "$flasher_image" | gzip | ssh "$target" "bash -o pipefail -c 'gzip -dc | docker load'"
ssh "$target" "mkdir -p '$REMOTE_DIR' && cat > '$REMOTE_DIR/docker-compose.$build_id.yml'" < docker-compose.yml
ssh "$target" bash -s -- "$REMOTE_DIR" "$release_image" "$flasher_image" "$build_id" \
    "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "$ROBOT_MODEL" "$MICROROS_UDP_PORT" "$FIRMWARE_DEVICE" "$ENABLE_OAK" "$OAK_CAMERA_MODE" "$ROBOT_NAMESPACE" "$ENABLE_FOXGLOVE" "$ENABLE_REALSENSE" "$REALSENSE_CAMERA_MODE" "$PUBLISH_ODOM_TF" \
    < scripts/flash-on-pi.sh
