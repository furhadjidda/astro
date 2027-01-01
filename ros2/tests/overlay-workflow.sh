#!/usr/bin/env bash
set -euo pipefail

# The argument is an empty scratch directory; no real Docker or SSH calls are made.
scratch="${1:?Pass an empty scratch directory}"
[[ -d "$scratch" && -z "$(ls -A "$scratch")" ]] || {
  echo "Scratch directory must already exist and be empty." >&2; exit 1;
}
scratch="$(cd "$scratch" && pwd)"
repo="$(cd "$(dirname "$0")/.." && pwd)"
real_docker="$(command -v docker)"
mkdir -p "$scratch/work/src/demo" "$scratch/work/scripts" "$scratch/work/firmware-flasher" "$scratch/config" "$scratch/bin" "$scratch/remote"
cp -a "$repo/../config/udev" "$scratch/config/udev"
cp "$repo/DockerFile" "$repo/.dockerignore" "$repo/astro.repos" \
  "$repo/docker-entrypoint.sh" "$repo/docker-compose.yml" "$repo/Makefile" "$repo/VERSION" "$scratch/work/"
cp "$repo/scripts/overlay.sh" "$repo/scripts/overlay-apply-on-pi.sh" "$scratch/work/scripts/"
cp "$repo/firmware-flasher/check_health.py" "$repo/firmware-flasher/read_version.py" "$scratch/work/firmware-flasher/"
printf '<package><name>demo</name></package>\n' > "$scratch/work/src/demo/package.xml"

cat > "$scratch/bin/ssh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
shift
cd "$MOCK_REMOTE"
export MOCK_REMOTE_CONTEXT=1
if [[ "$1" == bash && "$2" == -s ]]; then
  exec "$@"
fi
exec bash -c "$1"
EOF

cat > "$scratch/bin/docker" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
case "$1" in
  buildx)
    target= output= packages= dependency=
    while (($#)); do
      case "$1" in
        --target) target="$2"; shift ;;
        --output) output="$2"; shift ;;
        --build-arg) [[ "$2" != OVERLAY_PACKAGES=* ]] || packages="${2#*=}"; shift ;;
        --build-context)
          [[ "$2" != dependency-image=* ]] || dependency="${2#*=}"
          shift
          ;;
      esac
      shift
    done
    if [[ "$target" == overlay-fingerprint || "$target" == overlay-export ]]; then
      [[ "$dependency" == docker-image://ghcr.io/test/astro:dependencies ]] || {
        echo "Overlay build did not receive the dependency image context." >&2
        exit 1
      }
    fi
    case "$target" in
      overlay-fingerprint)
        mkdir -p "${output#type=local,dest=}"
        printf 'mock package versions\n' > "${output#type=local,dest=}/packages.txt"
        ;;
      overlay-export)
        printf '%s\n' "$packages" >> "$MOCK_BUILDS"
        tar -cf "${output#type=tar,dest=}" -C "$MOCK_PAYLOAD" .
        ;;
    esac
    ;;
  save) printf image ;;
  load) cat >/dev/null ;;
  image)
    if [[ "$*" == *'json .RootFS'* ]]; then
      printf '%s\n' "${MOCK_IMAGE_CONTENT:-matching image content}"
    elif [[ "${MOCK_REMOTE_CONTEXT:-}" == 1 ]]; then
      printf 'sha256:%064d\n' 2
    else
      printf 'sha256:%064d\n' 1
    fi
    ;;
  create) printf '123456789abc\n' ;;
  cp) printf 'baseline install\n' > "$3/baseline.txt" ;;
  rm) : ;;
  inspect) printf 'sha256:%064d\n' "${MOCK_CONTAINER_IMAGE:-2}" ;;
  compose)
    if [[ " $* " == *" ps -aq ros "* ]]; then
      printf '123456789abc\n'
    else
      printf '%s %s %s %s %s %s %s\n' "${ASTRO_ROBOT_MODEL:-unset}" "${ENABLE_OAK:-unset}" "${OAK_CAMERA_MODE:-unset}" "${ENABLE_FOXGLOVE:-unset}" "${ASTRO_ROBOT_NAMESPACE:-unset}" "${REALSENSE_CAMERA_MODE:-unset}" "$*" >> "$MOCK_COMPOSE"
      printf '%s\n' "${PUBLISH_ODOM_TF:-unset}" >> "$MOCK_ODOM_TF"
    fi
    ;;
  *) echo "Unexpected Docker invocation: $*" >&2; exit 1 ;;
esac
EOF
chmod +x "$scratch/bin/ssh" "$scratch/bin/docker"
mkdir -p "$scratch/payload"
printf 'overlay\n' > "$scratch/payload/local_setup.bash"
export MOCK_REMOTE="$scratch/remote" MOCK_PAYLOAD="$scratch/payload"
export MOCK_BUILDS="$scratch/builds" MOCK_COMPOSE="$scratch/compose"
export MOCK_ODOM_TF="$scratch/odom-tf"
export PATH="$scratch/bin:$PATH"
export DEPENDENCY_IMAGE=ghcr.io/test/astro:dependencies

cd "$scratch/work"
make overlay-init PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true
if make overlay-deploy PI=pi.local PI_USER=pi ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Mismatched robot model was not rejected." >&2
  exit 1
fi
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Mismatched camera settings were not rejected." >&2
  exit 1
fi
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd PACKAGE=demo; then
  echo "Mismatched Foxglove setting was not rejected." >&2
  exit 1
fi
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true REALSENSE_CAMERA_MODE=rgbd PACKAGE=demo; then
  echo "Mismatched RealSense mode was not rejected." >&2
  exit 1
fi
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PUBLISH_ODOM_TF=false PACKAGE=demo; then
  echo "Mismatched odometry TF setting was not rejected." >&2
  exit 1
fi
make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo
make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=another
[[ -z "$(grep -v '^burger true rgbd true robot1 rgb ' "$MOCK_COMPOSE")" ]]
[[ "$(tail -n 1 "$MOCK_BUILDS")" == "another demo" ]]
[[ -f "$MOCK_REMOTE/astro-robot/docker-compose.overlay.yml" ]]
"$real_docker" compose -f "$MOCK_REMOTE/astro-robot/docker-compose.yml" \
  -f "$MOCK_REMOTE/astro-robot/docker-compose.overlay.yml" config -q
baseline="$(<.overlay/current)"
[[ "$(<"$baseline/packages")" == $'another\ndemo' ]]
rm "$baseline/publish-odom-tf"
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Missing odometry TF setting in a new baseline was not rejected." >&2
  exit 1
fi
printf '%s\n' true > "$baseline/publish-odom-tf"
# A baseline created before the switch has no saved setting and implies true.
cp "$baseline/context/docker-compose.yml" "$scratch/new-compose.yml"
sed -i 's/"publish_odom_tf:=${PUBLISH_ODOM_TF:-true}", //g' "$baseline/context/docker-compose.yml"
cp "$baseline/context/docker-compose.yml" "$MOCK_REMOTE/astro-robot/docker-compose.yml"
cp "$baseline/context/docker-compose.yml" docker-compose.yml
rm "$baseline/publish-odom-tf"
make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PUBLISH_ODOM_TF=false PACKAGE=demo; then
  echo "Old baseline incorrectly accepted disabled odometry TF." >&2
  exit 1
fi
cp "$scratch/new-compose.yml" "$baseline/context/docker-compose.yml"
cp "$scratch/new-compose.yml" "$MOCK_REMOTE/astro-robot/docker-compose.yml"
cp "$scratch/new-compose.yml" docker-compose.yml
printf '%s\n' true > "$baseline/publish-odom-tf"
rm "$baseline/realsense-camera-mode"
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Missing RealSense mode in a new baseline was not rejected." >&2
  exit 1
fi
printf '%s\n' rgb > "$baseline/realsense-camera-mode"
printf '# changed\n' >> "$scratch/config/udev/rplidar.rules"
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Changed udev rules were not rejected." >&2
  exit 1
fi
cp "$baseline/context/udev-rules/rplidar.rules" "$scratch/config/udev/rplidar.rules"
export MOCK_IMAGE_CONTENT='different image content'
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Mismatched Pi image was not rejected." >&2
  exit 1
fi
unset MOCK_IMAGE_CONTENT
export MOCK_CONTAINER_IMAGE=3
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Mismatched running container was not rejected." >&2
  exit 1
fi
unset MOCK_CONTAINER_IMAGE
printf '# changed\n' >> "$MOCK_REMOTE/astro-robot/docker-compose.yml"
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Changed Pi Compose file was not rejected." >&2
  exit 1
fi
cp "$baseline/context/docker-compose.yml" "$MOCK_REMOTE/astro-robot/docker-compose.yml"
printf '<changed/>\n' >> src/demo/package.xml
if make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true PACKAGE=demo; then
  echo "Manifest change was not rejected." >&2
  exit 1
fi
make overlay-reset PI=pi.local PI_USER=pi ROBOT_MODEL=burger ENABLE_OAK=true OAK_CAMERA_MODE=rgbd ENABLE_FOXGLOVE=true
[[ "$(tail -n 1 "$MOCK_COMPOSE")" == "burger true rgbd true robot1 rgb "* ]]
[[ ! -s "$baseline/packages" ]]
make overlay-init PI=pi.local PI_USER=pi ROBOT_MODEL=waffle ENABLE_REALSENSE=true REALSENSE_CAMERA_MODE=rgbd PUBLISH_ODOM_TF=false
make overlay-deploy PI=pi.local PI_USER=pi ROBOT_MODEL=waffle ENABLE_REALSENSE=true REALSENSE_CAMERA_MODE=rgbd PUBLISH_ODOM_TF=false PACKAGE=demo
[[ "$(tail -n 1 "$MOCK_COMPOSE")" == "waffle false rgb false robot1 rgbd "* ]]
[[ "$(tail -n 1 "$MOCK_ODOM_TF")" == false ]]
echo "Overlay workflow mock test passed."
