#!/usr/bin/env bash
# 编译 + USB 烧录 ESP32-C3 固件（首次烧录 / 改过分区表 / 变砖时用；日常更新走 OTA，见 firmware/README.md）
#
# 用法:   ./flash_c3.sh [COM口]        默认 COM8
# 环境变量:
#   ARDUINO_CLI  arduino-cli 所在目录（里面有 arduino-cli.exe、data/、user/），默认 /d/arduino-cli
#   ESPTOOL      esptool 可执行文件，默认 $ARDUINO_CLI/data/packages/esp32/tools/esptool_py/4.6/esptool.exe
#
# 注意：固件体积大时 esptool stub 会上传失败（No serial data received），所以统一用 --no-stub。
set -e

REPO="$(cd "$(dirname "$0")" && pwd)"
SKETCH="$REPO/firmware/esp32c3_wifi_bridge3"
BUILD="${BUILD_DIR:-$REPO/build/c3wifi}"
ACLI="${ARDUINO_CLI:-/d/arduino-cli}"
ESPTOOL="${ESPTOOL:-$ACLI/data/packages/esp32/tools/esptool_py/4.6/esptool.exe}"
COM="${1:-COM8}"

export ARDUINO_DIRECTORIES_DATA="$ACLI/data"
export ARDUINO_DIRECTORIES_USER="$ACLI/user"

echo "[compile] $SKETCH"
"$ACLI/arduino-cli.exe" --no-color compile --fqbn "esp32:esp32:esp32c3:CDCOnBoot=cdc" \
  --build-path "$BUILD" "$SKETCH" 2>&1 | tr '\r' '\n' | grep -E "Sketch uses|error" || true

B="$BUILD/esp32c3_wifi_bridge3.ino"
echo "[flash] $COM"
"$ESPTOOL" --chip esp32c3 --port "$COM" --no-stub --baud 115200 \
  --before default_reset --after hard_reset write_flash \
  0x0 "$B.bootloader.bin" 0x8000 "$B.partitions.bin" 0x10000 "$B.bin" 2>&1 \
  | tr '\r' '\n' | grep -E "Wrote|Hash|error|A fatal" | tail -4
