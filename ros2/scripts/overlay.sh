#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
root="$PWD/.overlay"
mkdir -p "$root"
exec 9>"$root/lock"
flock -n 9 || { echo "Another overlay operation is running." >&2; exit 1; }

target="${PI_USER:+${PI_USER}@}${PI}"
case "$REMOTE_DIR" in
  ""|/*|*..*|*[!a-zA-Z0-9_./-]*)
    echo "REMOTE_DIR must be a simple path relative to the SSH home directory." >&2
    exit 1
    ;;
esac
for value in "$IMAGE" "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "$MICROROS_TRANSPORT" "$MICROROS_UDP_PORT" "$ROBOT_NAMESPACE"; do
  [[ "$value" =~ ^[a-zA-Z0-9_./:@-]+$ ]] || {
    echo "Invalid image or ROS environment value." >&2
    exit 1
  }
done
case "$ROBOT_MODEL" in
  burger|waffle) ;;
  *) echo "ROBOT_MODEL must be burger or waffle." >&2; exit 1 ;;
esac
[[ "$ROBOT_NAMESPACE" =~ ^[a-zA-Z][a-zA-Z0-9_]*$ ]] || {
  echo "ROBOT_NAMESPACE must be a valid ROS namespace." >&2; exit 1;
}
case "$ENABLE_OAK" in true|false) ;; *) echo "ENABLE_OAK must be true or false." >&2; exit 1 ;; esac
case "$ENABLE_REALSENSE" in true|false) ;; *) echo "ENABLE_REALSENSE must be true or false." >&2; exit 1 ;; esac
case "$ENABLE_FOXGLOVE" in true|false) ;; *) echo "ENABLE_FOXGLOVE must be true or false." >&2; exit 1 ;; esac
case "$PUBLISH_ODOM_TF" in true|false) ;; *) echo "PUBLISH_ODOM_TF must be true or false." >&2; exit 1 ;; esac
case "$OAK_CAMERA_MODE" in rgb|rgbd) ;; *) echo "OAK_CAMERA_MODE must be rgb or rgbd." >&2; exit 1 ;; esac
case "$REALSENSE_CAMERA_MODE" in rgb|rgbd) ;; *) echo "REALSENSE_CAMERA_MODE must be rgb or rgbd." >&2; exit 1 ;; esac
compose="IMAGE='$IMAGE' ROS_DOMAIN_ID='$ROS_DOMAIN_ID' RMW_IMPLEMENTATION='$RMW_IMPLEMENTATION' ASTRO_ROBOT_MODEL='$ROBOT_MODEL' ASTRO_ROBOT_NAMESPACE='$ROBOT_NAMESPACE' MICROROS_TRANSPORT='$MICROROS_TRANSPORT' MICROROS_UDP_PORT='$MICROROS_UDP_PORT' ENABLE_OAK='$ENABLE_OAK' OAK_CAMERA_MODE='$OAK_CAMERA_MODE' ENABLE_REALSENSE='$ENABLE_REALSENSE' REALSENSE_CAMERA_MODE='$REALSENSE_CAMERA_MODE' ENABLE_FOXGLOVE='$ENABLE_FOXGLOVE' PUBLISH_ODOM_TF='$PUBLISH_ODOM_TF' docker compose --project-name astro --file '$REMOTE_DIR/docker-compose.yml'"
image_format='{{.Os}}/{{.Architecture}} {{json .RootFS}} {{json .Config}}'

current_baseline() {
  test -f "$root/current" || { echo "Run make overlay-init first." >&2; exit 1; }
  baseline="$(<"$root/current")"
  test -d "$baseline" && test -f "$baseline/image-id" && test -f "$baseline/image-fingerprint" &&
    test -f "$baseline/robot-model" && test -f "$baseline/microros-transport" && test -f "$baseline/microros-port" &&
    test -f "$baseline/enable-oak" && test -f "$baseline/oak-camera-mode" && test -f "$baseline/enable-foxglove" &&
    test -f "$baseline/enable-realsense" || {
    echo "Overlay baseline is incomplete; run make overlay-init again." >&2; exit 1;
  }
  baseline_realsense_mode=rgb
  if [[ -f "$baseline/realsense-camera-mode" ]]; then
    baseline_realsense_mode="$(<"$baseline/realsense-camera-mode")"
  elif grep -Fq 'realsense_camera_mode:=' "$baseline/context/docker-compose.yml"; then
    echo "Overlay baseline is missing the RealSense mode; run make overlay-init again." >&2
    exit 1
  fi
  baseline_odom_tf=true
  if [[ -f "$baseline/publish-odom-tf" ]]; then
    baseline_odom_tf="$(<"$baseline/publish-odom-tf")"
  elif grep -Fq 'publish_odom_tf:=' "$baseline/context/docker-compose.yml"; then
    echo "Overlay baseline is missing the odometry TF setting; run make overlay-init again." >&2
    exit 1
  fi
  [[ "$(<"$baseline/target")" == "$target" && "$(<"$baseline/remote-dir")" == "$REMOTE_DIR" &&
     "$(<"$baseline/image")" == "$IMAGE" && "$(<"$baseline/domain")" == "$ROS_DOMAIN_ID" &&
     "$(<"$baseline/rmw")" == "$RMW_IMPLEMENTATION" && "$(<"$baseline/robot-model")" == "$ROBOT_MODEL" &&
     "$(<"$baseline/microros-transport")" == "$MICROROS_TRANSPORT" && "$(<"$baseline/microros-port")" == "$MICROROS_UDP_PORT" &&
     "$(<"$baseline/enable-oak")" == "$ENABLE_OAK" && "$(<"$baseline/oak-camera-mode")" == "$OAK_CAMERA_MODE" &&
     "$(<"$baseline/enable-realsense")" == "$ENABLE_REALSENSE" &&
     "$baseline_realsense_mode" == "$REALSENSE_CAMERA_MODE" &&
     "$(<"$baseline/enable-foxglove")" == "$ENABLE_FOXGLOVE" &&
     "$baseline_odom_tf" == "$PUBLISH_ODOM_TF" ]] || {
    echo "Target, image, ROS environment, robot model, camera, Foxglove, or odometry TF settings differ from the baseline." >&2; exit 1;
  }
}

check_image() {
  local expected remote_id remote_details remote_fingerprint container_id container_image local_compose remote_compose
  expected="$(<"$baseline/image-fingerprint")"
  remote_id="$(ssh "$target" "docker image inspect '$IMAGE' --format '{{.Id}}'")"
  [[ "$remote_id" =~ ^sha256:[a-f0-9]{64}$ ]] || {
    echo "Unexpected Pi image ID: $remote_id" >&2; exit 1;
  }
  remote_details="$(ssh "$target" "docker image inspect '$remote_id' --format '$image_format'")"
  remote_fingerprint="$(printf '%s\n' "$remote_details" | sha256sum | cut -d ' ' -f1)"
  [[ "$remote_fingerprint" == "$expected" ]] || {
    echo "Pi image differs from the overlay baseline; run overlay-init again." >&2; exit 1;
  }
  local_compose="$(sha256sum "$baseline/context/docker-compose.yml" | cut -d ' ' -f1)"
  remote_compose="$(ssh "$target" "sha256sum '$REMOTE_DIR/docker-compose.yml' | cut -d ' ' -f1")"
  [[ "$remote_compose" == "$local_compose" ]] || {
    echo "Pi Compose file differs from the overlay baseline." >&2; exit 1;
  }
  checked_remote_id="$remote_id"
  checked_compose="$local_compose"
  container_id="$(ssh "$target" "$compose ps -aq ros")"
  if [[ -z "$container_id" ]]; then
    [[ "${1:-}" == allow-missing ]] || { echo "Pi service does not exist." >&2; exit 1; }
  else
    [[ "$container_id" =~ ^[a-f0-9]{12,64}$ ]] || {
      echo "Unexpected container ID: $container_id" >&2; exit 1;
    }
    container_image="$(ssh "$target" "docker inspect '$container_id' --format '{{.Image}}'")"
    [[ "$container_image" == "$remote_id" ]] || {
      echo "Service image differs from the overlay baseline." >&2; exit 1;
    }
  fi
}

manifest_hashes() {
  ( cd "$1"; find src -path src/external -prune -o -name package.xml -type f -print0 |
      sort -z | xargs -0 -r sha256sum )
}

case "${1:-}" in
  overlay-init)
    baseline="$(mktemp -d "$root/baseline.XXXXXXXX")"
    mkdir -p "$baseline/context" "$baseline/expected/install" "$baseline/expected/runtime-lib"
    tar --exclude=src/external -cf - src DockerFile .dockerignore astro.repos \
      docker-entrypoint.sh docker-compose.yml Makefile VERSION firmware-flasher/check_health.py \
      firmware-flasher/read_version.py | tar -xf - -C "$baseline/context"
    cp -a ../config/udev "$baseline/context/udev-rules"
    make -C "$baseline/context" deploy PI="$PI" PI_USER="$PI_USER" IMAGE="$IMAGE" \
      REMOTE_DIR="$REMOTE_DIR" ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
      RMW_IMPLEMENTATION="$RMW_IMPLEMENTATION" ROBOT_MODEL="$ROBOT_MODEL" ROBOT_NAMESPACE="$ROBOT_NAMESPACE" MICROROS_TRANSPORT="$MICROROS_TRANSPORT" \
      MICROROS_UDP_PORT="$MICROROS_UDP_PORT" BUILD_JOBS="$BUILD_JOBS" \
      ENABLE_OAK="$ENABLE_OAK" OAK_CAMERA_MODE="$OAK_CAMERA_MODE" ENABLE_REALSENSE="$ENABLE_REALSENSE" REALSENSE_CAMERA_MODE="$REALSENSE_CAMERA_MODE" ENABLE_FOXGLOVE="$ENABLE_FOXGLOVE" PUBLISH_ODOM_TF="$PUBLISH_ODOM_TF" \
      PARALLEL_WORKERS="$PARALLEL_WORKERS" UDEV_RULES_DIR=udev-rules
    docker image inspect "$IMAGE" --format '{{.Id}}' > "$baseline/image-id"
    image_id="$(<"$baseline/image-id")"
    docker image inspect "$image_id" --format "$image_format" | sha256sum | cut -d ' ' -f1 > "$baseline/image-fingerprint"
    printf '%s\n' "$target" > "$baseline/target"
    printf '%s\n' "$REMOTE_DIR" > "$baseline/remote-dir"
    printf '%s\n' "$IMAGE" > "$baseline/image"
    printf '%s\n' "$ROS_DOMAIN_ID" > "$baseline/domain"
    printf '%s\n' "$RMW_IMPLEMENTATION" > "$baseline/rmw"
    printf '%s\n' "$ROBOT_MODEL" > "$baseline/robot-model"
    printf '%s\n' "$MICROROS_TRANSPORT" > "$baseline/microros-transport"
    printf '%s\n' "$MICROROS_UDP_PORT" > "$baseline/microros-port"
    printf '%s\n' "$ENABLE_OAK" > "$baseline/enable-oak"
    printf '%s\n' "$ENABLE_REALSENSE" > "$baseline/enable-realsense"
    printf '%s\n' "$REALSENSE_CAMERA_MODE" > "$baseline/realsense-camera-mode"
    printf '%s\n' "$OAK_CAMERA_MODE" > "$baseline/oak-camera-mode"
    printf '%s\n' "$ENABLE_FOXGLOVE" > "$baseline/enable-foxglove"
    printf '%s\n' "$PUBLISH_ODOM_TF" > "$baseline/publish-odom-tf"
    check_image
    container="$(docker create --platform linux/arm64 "$image_id")"
    trap 'docker rm "$container" >/dev/null' EXIT
    docker cp "$container:/ws/install/." "$baseline/expected/install/"
    docker cp "$container:/opt/ros/jazzy/lib/." "$baseline/expected/runtime-lib/"
    docker rm "$container" >/dev/null
    trap - EXIT
    docker buildx build --platform linux/arm64 --target overlay-fingerprint \
      --build-context "dependency-image=docker-image://$DEPENDENCY_IMAGE" \
      --build-context "overlay-baseline=$baseline/expected" \
      --build-arg "BUILD_JOBS=$BUILD_JOBS" --build-arg "PARALLEL_WORKERS=$PARALLEL_WORKERS" \
      --output "type=local,dest=$baseline/metadata" \
      -f "$baseline/context/DockerFile" "$baseline/context"
    cp "$baseline/metadata/packages.txt" "$baseline/expected/packages.txt"
    manifest_hashes "$baseline/context" > "$baseline/manifests"
    : > "$baseline/packages"
    printf '%s\n' "$baseline" > "$root/current"
    echo "Overlay baseline initialized. Existing baseline snapshots were retained."
    ;;

  overlay-deploy)
    current_baseline
    [[ "${PACKAGE:-}" =~ ^[a-zA-Z][a-zA-Z0-9_]*$ ]] || {
      echo "Set PACKAGE to one local ROS package name." >&2; exit 1;
    }
    for file in DockerFile .dockerignore astro.repos docker-entrypoint.sh docker-compose.yml; do
      cmp -s "$file" "$baseline/context/$file" || {
        echo "$file changed; create a new baseline with make overlay-init." >&2; exit 1;
      }
    done
    if ! diff -qr ../config/udev "$baseline/context/udev-rules"; then
      echo "udev rules changed; create a new baseline with make overlay-init." >&2
      exit 1
    fi
    if ! diff -u "$baseline/manifests" <(manifest_hashes "$PWD"); then
      echo "Package manifests changed; create a new baseline." >&2
      exit 1
    fi
    check_image
    packages="$( { cat "$baseline/packages"; printf '%s\n' "$PACKAGE"; } | sort -u | paste -sd ' ' -)"
    archive="$baseline/overlay.tar"
    docker buildx build --platform linux/arm64 --target overlay-export \
      --build-context "dependency-image=docker-image://$DEPENDENCY_IMAGE" \
      --build-context "overlay-source=$PWD" \
      --build-context "overlay-baseline=$baseline/expected" \
      --build-arg "OVERLAY_PACKAGES=$packages" --build-arg "BUILD_JOBS=$BUILD_JOBS" \
      --build-arg "PARALLEL_WORKERS=$PARALLEL_WORKERS" \
      --output "type=tar,dest=$archive" -f "$baseline/context/DockerFile" "$baseline/context"
    printf '%s\n' "$packages" | tr ' ' '\n' > "$baseline/packages"
    check_image
    release="$(ssh "$target" "mkdir -p '$REMOTE_DIR/.overlays' && mktemp -d '$REMOTE_DIR/.overlays/release.XXXXXXXX'")"
    [[ "$release" == "$REMOTE_DIR"/.overlays/release.* && "$release" != *[!a-zA-Z0-9_./-]* ]] || {
      echo "Unexpected remote overlay directory: $release" >&2; exit 1;
    }
    gzip -c "$archive" | ssh "$target" "tar -xzf - -C '$release'"
    release_name="${release##*/}"
    ssh "$target" "cat > '$REMOTE_DIR/docker-compose.overlay.next.yml'" <<EOF
services:
  ros:
    volumes:
      - ./.overlays/$release_name:/opt/astro-overlay:ro
    entrypoint:
      - /bin/bash
      - -c
      - 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && source /opt/astro-overlay/local_setup.bash && exec "\$\$@"'
      - --
EOF
    ssh "$target" bash -s -- "$REMOTE_DIR" "$IMAGE" "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" \
      "$ROBOT_MODEL" "$MICROROS_TRANSPORT" "$MICROROS_UDP_PORT" "$checked_remote_id" "$checked_compose" deploy "$ENABLE_OAK" "$OAK_CAMERA_MODE" "$ROBOT_NAMESPACE" "$ENABLE_FOXGLOVE" "$ENABLE_REALSENSE" "$REALSENSE_CAMERA_MODE" "$PUBLISH_ODOM_TF" \
      < scripts/overlay-apply-on-pi.sh
    echo "Overlay deployed for: $packages"
    ;;

  overlay-reset)
    current_baseline
    check_image allow-missing
    ssh "$target" bash -s -- "$REMOTE_DIR" "$IMAGE" "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" \
      "$ROBOT_MODEL" "$MICROROS_TRANSPORT" "$MICROROS_UDP_PORT" "$checked_remote_id" "$checked_compose" reset "$ENABLE_OAK" "$OAK_CAMERA_MODE" "$ROBOT_NAMESPACE" "$ENABLE_FOXGLOVE" "$ENABLE_REALSENSE" "$REALSENSE_CAMERA_MODE" "$PUBLISH_ODOM_TF" \
      < scripts/overlay-apply-on-pi.sh
    : > "$baseline/packages"
    echo "Baseline service restored. Overlay files were retained on the Pi."
    ;;

  *)
    echo "Usage: overlay.sh overlay-init|overlay-deploy|overlay-reset" >&2
    exit 2
    ;;
esac
