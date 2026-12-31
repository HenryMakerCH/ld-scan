# ESP32-C3 Wi-Fi 桥固件

`esp32c3_wifi_bridge3/` 是当前使用的固件，运行在 **ESP32-C3 SuperMini** 上，把 LD19/LD 兼容
dToF 雷达、TMC2209 步进云台、AS5600 磁编码器桥接成一条 TCP 数据流，供 `scan_low.py` 采集。
板子本身的 USB 只用来供电和看串口日志，数据全部走 Wi-Fi。

## 接线

| 器件 | 引脚 | ESP32-C3 GPIO |
|---|---|---|
| 雷达 LD19 | TX → | GPIO20 (UART RX)，230400 8N1 |
| 雷达 LD19 | RX ← | GPIO21 (UART TX) |
| 雷达 LD19 | 5V / GND | 5V（峰值 ~300 mA）/ 共地 |
| TMC2209 | STEP / DIR / EN | GPIO0 / GPIO1 / GPIO3（EN 低有效） |
| TMC2209 | MS1 / MS2 | 3V3（1/16 细分 → 3200 步/圈） |
| TMC2209 | VIO / VM / GND | 3V3 / 12V / 共地 |
| AS5600 | SDA / SCL / DIR | GPIO4 / GPIO5 / GND（I²C 地址 0x36，VCC=3V3） |

⚠ AS5600 的 3V3 没有防反接，VCC/GND 接反会烧模块；接线前先量 3V3 = 3.3 V。

## 烧录前必改

固件顶部的 Wi-Fi 配置是占位符，必须换成你自己的：

```cpp
static const char *WIFI_SSID = "YOUR_WIFI_SSID";
static const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
static const uint8_t BSSID[6] = {0, 0, 0, 0, 0, 0};   // 可选：路由器 2.4G MAC，可加快连接
```

设备以 STA 模式连 2.4G 路由器，静态 IP（默认 `192.168.1.101`），TCP server 端口 **8889**。
ArduinoOTA：UDP 3232，hostname `ld-lidar`，password `ldscan`。

## 编译 / USB 烧录

需要 `arduino-cli` 与 `esp32` core 3.0.7：

```bash
arduino-cli compile --fqbn "esp32:esp32:esp32c3:CDCOnBoot=cdc" \
  --build-path build/c3wifi firmware/esp32c3_wifi_bridge3
```

首次烧录（或改过分区表 / 变砖）走 USB，用 `--no-stub`：

```bash
B=build/c3wifi/esp32c3_wifi_bridge3.ino
esptool.exe --chip esp32c3 --port COMx --no-stub --baud 115200 \
  --before default_reset --after hard_reset write_flash \
  0x0 "$B.bootloader.bin" 0x8000 "$B.partitions.bin" 0x10000 "$B.bin"
```

`flash_c3.sh` 是作者机器上的编译 + 烧录封装脚本，路径和 COM 号自己改。

## OTA（日常更新）

```bash
python espota.py -i 192.168.1.101 -p 3232 -a ldscan -f build/c3wifi/esp32c3_wifi_bridge3.ino.bin
```

ArduinoOTA 开始时会自动停雷达 + 关电机；OTA 成功后设备重启。

## 协议要点

- **数据流**是无分隔符的混合流：47 B 雷达帧（`0x54 0x2C …`，12 点/帧）和文本行混在一起，
  文本行有 `#ENC <raw> <status> <ok>`（每 5 ms，AS5600 绝对角）和 `#STEP …` 回执。
  解析方要在 bytes 上按帧结构切，**不能按 `\n` 切行**（雷达帧里任意字节都可能是 `0x0A`）。
- **步进控制帧** 8 字节：`0xF0 <op> <int32 LE value> <speed> <crc8>`，
  op `0x10` 相对 / `0x11` 绝对 / `0x12` 使能 / `0x13` 设零 / `0x14` 查询；`speed` 字节 = 步/s ÷ 5。
- 雷达命令：`54 A0 04 00 00 00 00 5E` 启动，`54 A1 …` 停止，`54 A2 04 <dps LE16> 00 00 <crc>` 设转速。
- 串口日志（115200，每 2 s 一行）：`wifi=up ip=192.168.1.101 clients=1 rssi=-56 txp=19.5 rx=.. tx=.. lost=0 ring=0`。

## 坑

- 该 SuperMini 的 Wi-Fi 发射功率**连接阶段必须 8.5 dBm**（19.5 档扫不到 / 连不上 AP），连上后在主循环里切到
  19.5 dBm，掉线切回 8.5；NVS `bootTries` 连续重启 > 3 次就停在 8.5（防 brownout 砖）。
- 雷达发过停止命令或多次复位后会卡在停止态，`54 A0` 唤不醒 → 断电 2 s 重上电。
- 板子只由 USB 供电，拔掉 USB = 断电；重启后 10–30 s 内 TCP 8889 连不上是正常的，重试即可。
- `WiFiClient::availableForWrite()` 在 esp32 core 3.0.7 恒返回 0，发数据走 `fd()` + `lwip_send(..., MSG_DONTWAIT)`。
- 单核 C3 被阻塞一下（如阻塞式步进）就全局停摆，所以步进必须非阻塞；要更稳可以换双核 ESP32 / S3。
