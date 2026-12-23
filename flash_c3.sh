#!/usr/bin/env bash
# 编译 + 烧录 ESP32-C3（COM8）
# 用法: ./flash_c3.sh [sketch相对目录] [build目录名]
# 例:   ./flash_c3.sh firmware/esp32c3_wifi_bridge c3wifi
# 注意：WiFi 固件体积大时 esptool stub 会上传失败（No serial data received），所以统一用 --no-stub
set -e
cd "$(dirname "$0")"
SKETCH=${1:-firmware/esp32c3_wifi_bridge}
BUILD=${2:-c3wifi}
NAME=$(basename "$SKETCH")
export ARDUINO_DIRECTORIES_DATA='D:\arduino-cli\data'
export ARDUINO_DIRECTORIES_USER='D:\arduino-cli\user'
cd /d/arduino-cli

./arduino-cli.exe --no-color compile --fqbn "esp32:esp32:esp32c3:CDCOnBoot=cdc" \
  --build-path "D:\\arduino-cli\\build\\$BUILD" "D:\\hermes\\ld-lidar\\$SKETCH" 2>&1 \
  | tr '\r' '\n' | grep -E "Sketch uses|error" | head -6

B="D:/arduino-cli/build/$BUILD/$NAME"
./data/packages/esp32/tools/esptool_py/4.6/esptool.exe --chip esp32c3 --port COM8 --no-stub --baud 115200 \
  --before default_reset --after hard_reset write_flash \
  0x0 "$B.ino.bootloader.bin" 0x8000 "$B.ino.partitions.bin" 0x10000 "$B.ino.bin" 2>&1 \
  | tr '\r' '\n' | grep -E "Wrote|Hash|error|A fatal" | tail -4
