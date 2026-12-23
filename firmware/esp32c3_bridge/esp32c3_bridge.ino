/*
  ESP32-C3 SuperMini · LD/STL 360° ToF 雷达透传桥
  ------------------------------------------------------------
  接线（ESP32-C3 SuperMini）:
    雷达 TX  -> GPIO20   (ESP 的 RX)
    雷达 RX  <- GPIO21   (ESP 的 TX)
    雷达 5V  -> 5V,  雷达 GND -> GND

  行为:
    PC (USB CDC, /dev/ttyACM 或 COMx)  <->  雷达 UART 230400 8N1
    - 上电压发送启动命令 54 A0 04 00 00 00 00 5E
    - 1.5 s 收不到雷达数据就补发启动命令
    - PC 发来的字节（启动/停止/设转速 A0/A1/A2）原样透传给雷达

  Arduino IDE 设置:
    开发板: ESP32C3 Dev Module
    USB CDC On Boot: Enabled      <-- 必须（让 Serial 走 USB-Serial-JTAG）
    Flash Size: 4MB, Partition: Default
*/
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};
static const int PIN_RX = 20;   // ESP 收 <- 雷达 TX
static const int PIN_TX = 21;   // ESP 发 -> 雷达 RX
static const uint32_t LIDAR_BAUD = 230400;

static uint32_t lastFromLidar = 0;
static uint32_t lastCmd = 0;
static bool autoStart = true;     // 上游发过 A1(暂停) 后就不再自动补发启动命令，否则暂停会被立刻“救活”

void setup() {
  Serial.begin(115200);                                  // USB CDC，波特率无意义
  Serial1.begin(LIDAR_BAUD, SERIAL_8N1, PIN_RX, PIN_TX); // UART1 映射到 GPIO20/21
  delay(150);
  Serial1.write(START_CMD, sizeof(START_CMD));
  Serial1.flush();
  lastCmd = millis();
}

void loop() {
  static uint8_t buf[2048];

  // 雷达 -> PC
  size_t n = 0;
  while (Serial1.available() && n < sizeof(buf)) buf[n++] = (uint8_t)Serial1.read();
  if (n) {
    Serial.write(buf, n);
    lastFromLidar = millis();
  }

  // PC -> 雷达（启动 / 暂停 / 转速 指令透传）
  static uint8_t cmd[256];
  size_t m = 0;
  while (Serial.available() && m < sizeof(cmd)) cmd[m++] = (uint8_t)Serial.read();
  if (m) {
    Serial1.write(cmd, m);
    Serial1.flush();
    lastCmd = millis();
    for (size_t i = 0; i + 1 < m; i++) {          // 54 A1 = 暂停，54 A0 = 启动
      if (cmd[i] == 0x54 && cmd[i + 1] == 0xA1) autoStart = false;
      if (cmd[i] == 0x54 && cmd[i + 1] == 0xA0) autoStart = true;
    }
  }

  // 上电不自转：长时间没输出就补发启动命令（上游要求暂停时不补发）
  if (autoStart && millis() - lastFromLidar > 1500 && millis() - lastCmd > 1000) {
    Serial1.write(START_CMD, sizeof(START_CMD));
    Serial1.flush();
    lastCmd = millis();
  }
  delay(1);
}
