#!/usr/bin/env bash
set -euo pipefail

scratch="${1:?Pass an empty scratch directory}"
[[ -d "$scratch" && -z "$(ls -A "$scratch")" ]] || { echo "Scratch directory must be empty." >&2; exit 1; }
scratch="$(cd "$scratch" && pwd)"
repo="$(cd "$(dirname "$0")/../../.." && pwd)"
mkdir -p "$scratch/bin"
cat > "$scratch/bin/west" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
printf '%s\n' "$*" >> "$WEST_LOG"
if [[ "$1" == build ]]; then
    app=
    overlay=
    conf=
    for arg in "$@"; do
        case "$arg" in
            app_*) app="$arg" ;;
            -DDTC_OVERLAY_FILE=*) overlay="${arg#*=}" ;;
            -DEXTRA_CONF_FILE=*) conf="${arg#*=}" ;;
        esac
    done
    if [[ "$overlay" != boards/adafruit_feather_s3.overlay ||
          ( "$app" != app_bluetooth && "$app" != app_sd_card_fs ) ]]; then
        [[ -f "$app/$overlay" && -f "$app/$conf" ]]
    fi
fi
EOF
chmod +x "$scratch/bin/west"
export PATH="$scratch/bin:$PATH" WEST_LOG="$scratch/west.log"
cd "$repo"

check_build() {
    local model="$1" app="$2" board="$3" overlay="$4" conf="$5"
    : > "$WEST_LOG"
    ROBOT_MODEL="$model" just zephyr "$app" "$board"
    grep -F -- "-DDTC_OVERLAY_FILE=$overlay -DEXTRA_CONF_FILE=$conf" "$WEST_LOG" > /dev/null
}

for model in burger waffle; do
    check_build "$model" app_microros_node rak \
        "boards/rak_wireless_rak3312_${model}.overlay" "boards/rak_wireless_rak3312_${model}.conf"
done
: > "$WEST_LOG"
env -u ROBOT_MODEL just zephyr app_microros_node rak
grep -F -- '-DDTC_OVERLAY_FILE=boards/rak_wireless_rak3312_waffle.overlay -DEXTRA_CONF_FILE=boards/rak_wireless_rak3312_waffle.conf' "$WEST_LOG" > /dev/null
for app in app_sensor_node app_bluetooth app_sd_card_fs; do
    check_build burger "$app" rak boards/rak_wireless_rak3312.overlay boards/rak_wireless_rak3312.conf
done
for app in app_microros_node app_sensor_node app_bluetooth app_sd_card_fs; do
    check_build burger "$app" feather boards/adafruit_feather_s3.overlay boards/adafruit_feather_s3.conf
done
: > "$WEST_LOG"
ROBOT_MODEL=burger just zephyr-examples rak
grep -F -- '-DDTC_OVERLAY_FILE=boards/rak_wireless_rak3312.overlay -DEXTRA_CONF_FILE=boards/rak_wireless_rak3312.conf' "$WEST_LOG" > /dev/null
: > "$WEST_LOG"
ROBOT_MODEL=burger just zephyr-examples feather
grep -F -- '-DDTC_OVERLAY_FILE=boards/adafruit_feather_s3.overlay -DEXTRA_CONF_FILE=boards/adafruit_feather_s3.conf' "$WEST_LOG" > /dev/null
: > "$WEST_LOG"
ROBOT_MODEL=burger just zephyr-microros-rak /dev/test
grep -F -- '-DDTC_OVERLAY_FILE=boards/rak_wireless_rak3312_burger.overlay -DEXTRA_CONF_FILE=boards/rak_wireless_rak3312_burger.conf' "$WEST_LOG" > /dev/null
grep -F -- 'flash --esp-device /dev/test' "$WEST_LOG" > /dev/null
: > "$WEST_LOG"
if ROBOT_MODEL=invalid just zephyr app_microros_node rak; then
    echo "Expected invalid model failure" >&2
    exit 1
fi
[[ ! -s "$WEST_LOG" ]]

cat > "$scratch/bin/make" <<'EOF'
#!/usr/bin/env bash
exit 0
EOF
cat > "$scratch/bin/python3" <<'EOF'
#!/usr/bin/env bash
if [[ "$1" == -c ]]; then
    echo 0123456789abcdef0123456789abcdef
else
    printf '%s\n' "$ROBOT_MODEL" > "$WEST_LOG"
    exit 23
fi
EOF
chmod +x "$scratch/bin/make" "$scratch/bin/python3"
for model in burger waffle; do
    : > "$WEST_LOG"
    status=0
    PI=pi.local PI_USER=pi IMAGE=astro REMOTE_DIR=astro ROBOT_MODEL="$model" \
        ROS_DOMAIN_ID=10 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROBOT_NAMESPACE=robot1 \
        MICROROS_UDP_PORT=8888 FIRMWARE_DEVICE=/dev/test ENABLE_OAK=false OAK_CAMERA_MODE=rgb \
        BUILD_JOBS=1 PARALLEL_WORKERS=1 bash ros2/scripts/deploy-firmware.sh || status=$?
    [[ "$status" == 23 && "$(cat "$WEST_LOG")" == "$model" ]]
done
echo "Zephyr build selection test passed."
