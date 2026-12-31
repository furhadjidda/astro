#!/usr/bin/env bash
set -euo pipefail

scratch="${1:?Pass an empty scratch directory}"
[[ -d "$scratch" && -z "$(ls -A "$scratch")" ]] || { echo "Scratch directory must be empty." >&2; exit 1; }
scratch="$(cd "$scratch" && pwd)"
repo="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$scratch/bin" "$scratch/home" "$scratch/remote"
cat > "$scratch/bin/docker" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
printf '%s\n' "$*" >> "$MOCK_LOG"
case "$*" in
    *" --check") [[ "${FAIL_AT:-}" != check ]] || exit 1; printf '%s\n' "$BUILD_ID" ;;
    *" --flash") [[ "${FAIL_AT:-}" != flash ]] || exit 1 ;;
    *" stop ros") : ;;
    *" up -d") printf 'camera %s %s foxglove %s realsense %s %s odom_tf %s\n' "$ENABLE_OAK" "$OAK_CAMERA_MODE" "$ENABLE_FOXGLOVE" "$ENABLE_REALSENSE" "$REALSENSE_CAMERA_MODE" "$PUBLISH_ODOM_TF" >> "$MOCK_LOG" ;;
    *" ps -q ros") echo container-id ;;
    exec*) [[ "${FAIL_AT:-}" != health ]] || exit 1 ;;
    update*) : ;;
    *) echo "Unexpected command: $*" >&2; exit 1 ;;
esac
EOF
chmod +x "$scratch/bin/docker"
export HOME="$scratch/home" PATH="$scratch/bin:$PATH" MOCK_LOG="$scratch/log"
unset ZEPHYR_VENV ZEPHYR_SDK_INSTALL_DIR
mkdir -p "$scratch/deploy/scripts" "$HOME/.venvs/zephyr-4.4/bin" "$HOME/zephyr-sdk-1.0.1"
cat > "$HOME/.venvs/zephyr-4.4/bin/activate" <<'EOF'
export VIRTUAL_ENV="$HOME/.venvs/zephyr-4.4"
export PATH="$VIRTUAL_ENV/bin:$PATH"
EOF
cat > "$scratch/deploy/scripts/deploy-firmware.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
[[ "$VIRTUAL_ENV" == "$EXPECTED_VENV" ]]
[[ "$PATH" == "$VIRTUAL_ENV/bin:"* ]]
[[ "$ZEPHYR_SDK_INSTALL_DIR" == "$EXPECTED_SDK" ]]
[[ "$RMW_IMPLEMENTATION" == "$EXPECTED_RMW" ]]
[[ "$ENABLE_OAK" == "$EXPECTED_OAK" && "$OAK_CAMERA_MODE" == "$EXPECTED_MODE" ]]
[[ "$REALSENSE_CAMERA_MODE" == "$EXPECTED_REALSENSE_MODE" ]]
[[ "$ENABLE_FOXGLOVE" == "$EXPECTED_FOXGLOVE" ]]
[[ "$PUBLISH_ODOM_TF" == "$EXPECTED_ODOM_TF" ]]
echo deployed >> "$MOCK_LOG"
EOF
export EXPECTED_VENV="$HOME/.venvs/zephyr-4.4" EXPECTED_SDK="$HOME/zephyr-sdk-1.0.1"
export EXPECTED_RMW=rmw_cyclonedds_cpp
export EXPECTED_OAK=false EXPECTED_MODE=rgb
export EXPECTED_REALSENSE_MODE=rgb
export EXPECTED_FOXGLOVE=false
export EXPECTED_ODOM_TF=true
make_deploy() {
    make --no-print-directory -C "$scratch/deploy" -f "$repo/Makefile" \
        deploy PI=pi.local FLASH_FIRMWARE=1 "$@"
}
make_deploy
grep -q '^deployed$' "$MOCK_LOG"
EXPECTED_RMW=rmw_fastrtps_cpp make_deploy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPECTED_OAK=true EXPECTED_MODE=rgbd make_deploy ENABLE_OAK=true OAK_CAMERA_MODE=rgbd
EXPECTED_REALSENSE_MODE=rgbd make_deploy REALSENSE_CAMERA_MODE=rgbd
EXPECTED_FOXGLOVE=true make_deploy ENABLE_FOXGLOVE=true
EXPECTED_ODOM_TF=false make_deploy PUBLISH_ODOM_TF=false
mkdir -p "$scratch/custom venv/bin" "$scratch/custom sdk"
cat > "$scratch/custom venv/bin/activate" <<'EOF'
export VIRTUAL_ENV="$EXPECTED_VENV"
export PATH="$VIRTUAL_ENV/bin:$PATH"
EOF
export EXPECTED_VENV="$scratch/custom venv" EXPECTED_SDK="$scratch/custom sdk"
make_deploy ZEPHYR_VENV="$EXPECTED_VENV" ZEPHYR_SDK_INSTALL_DIR="$EXPECTED_SDK"
for missing in ZEPHYR_VENV ZEPHYR_SDK_INSTALL_DIR; do
    : > "$MOCK_LOG"
    if make_deploy "$missing=$scratch/missing" > "$scratch/error" 2>&1; then
        echo "Expected missing $missing failure" >&2
        exit 1
    fi
    grep -q "Set $missing" "$scratch/error"
    [[ ! -s "$MOCK_LOG" ]]
done
export BUILD_ID=0123456789abcdef0123456789abcdef
cd "$scratch/remote"
ln -s /dev/null "$scratch/firmware-device"
args=(astro-robot ros-image flash-image "$BUILD_ID" 10 rmw_cyclonedds_cpp waffle 8888 "$scratch/firmware-device" true rgbd robot1 true true rgbd false)
mkdir astro-robot
run_case() {
    : > "$MOCK_LOG"
    printf 'services: {}\n' > astro-robot/docker-compose.yml
    printf 'services: {}\n' > "astro-robot/docker-compose.$BUILD_ID.yml"
    bash "$repo/scripts/flash-on-pi.sh" "${args[@]}"
}

run_case
grep -q '^camera true rgbd foxglove true realsense true rgbd odom_tf false$' "$MOCK_LOG"
grep -q -- '--flash' "$MOCK_LOG"
grep -q -- '--device /dev/null:/dev/null --env FIRMWARE_DEVICE=/dev/null flash-image --flash' "$MOCK_LOG"
! grep -q -- '/dev/astro-flash' "$MOCK_LOG"
grep -q ' update\|^update ' "$MOCK_LOG"
for failure in check flash health; do
    if FAIL_AT="$failure" run_case; then
        echo "Expected $failure failure" >&2
        exit 1
    fi
    case "$failure" in
        check) ! grep -q 'stop ros' "$MOCK_LOG" ;;
        flash) ! grep -q 'up -d' "$MOCK_LOG" ;;
        health) [[ "$(grep -c 'stop ros' "$MOCK_LOG")" == 2 ]] ;;
    esac
done
exec 8>"$HOME/.astro-deploy.lock"
flock -n 8
if run_case; then
    echo "Expected deployment lock failure" >&2
    exit 1
fi
[[ ! -s "$MOCK_LOG" ]]
flock -u 8
echo "Firmware deployment workflow mock test passed."
