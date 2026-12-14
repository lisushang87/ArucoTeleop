#!/usr/bin/env bash
# Headless HaptiLink demo: configuration check, tag generation, STM32 firmware
# builds (+ the repository's own firmware verifier), offline tracking accuracy
# on synthetic frames, and the ROS 2 capture pipeline end to end with a
# synthetic camera and emulated gloves. Prints "[demo] RESULT: PASS|FAIL".
set -uo pipefail
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
DEMO="$REPO/docker/demo"
OUT="${DEMO_OUT:-$(mktemp -d -t haptilink_demo.XXXXXX)}"
mkdir -p "$OUT"
JOBS="${MAKE_JOBS:-3}"
# shellcheck disable=SC1091
set +u; source /opt/ros/humble/setup.bash; set -u
cd "$REPO" || exit 1
echo "[demo] outputs in $OUT (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0})"
status=0
step() {
    local name="$1"; shift
    echo "[demo] ---- $name"
    if "$@"; then echo "[demo] $name: ok"; else echo "[demo] $name: FAILED"; status=1; fi
}

step "config check (tools.check_config)" python3 -B -m tools.check_config
step "tag generation (tools.generate_aruco_tags)" python3 -B -m tools.generate_aruco_tags --output "$OUT/tags"

build_firmware() {
    rm -rf "$OUT/STM32" && cp -r "$REPO/STM32" "$OUT/STM32" || return 1
    local args
    for args in "PROFILE=100" "PROFILE=500" "PROFILE=1000 ADC_MODE=fast" "CHANNELS=6 PROFILE=100"; do
        echo "[demo] firmware: build_linux.bash $args"
        # shellcheck disable=SC2086
        bash "$OUT/STM32/build_linux.bash" $args -j"$JOBS" > "$OUT/firmware_build.log" 2>&1 \
            || { tail -20 "$OUT/firmware_build.log"; return 1; }
        grep -E "^ +text|glove_|FLASH:|RAM:|Firmware check" "$OUT/firmware_build.log" | grep -v -- "-o " | tail -5
    done
}
step "STM32F103C8 firmware (arm-none-eabi-gcc + verify_firmware.py)" build_firmware

step "glove emulator (host build of USER/glove_protocol.h)" \
    gcc -O2 -Wall -Wextra -I "$REPO/STM32/src/USER" -o "$OUT/glove_emulator" "$DEMO/glove_emulator.c" -lm

step "offline tracking accuracy" env DEMO_OUT="$OUT" python3 -B "$DEMO/check_tracking.py"
step "ROS 2 capture pipeline" env DEMO_OUT="$OUT" python3 -B "$DEMO/pipeline_demo.py" --emulator "$OUT/glove_emulator"

if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
