// 诊断固件 v7：UART0(GPIO20 RX / GPIO21 TX) 每 500 ms 发启动命令 + 每 1 s 发 64 字节探针；
// 打印 rx/s。用法：
//   - 接着雷达时 rx/s 应为 ~17000（正常点云）
//   - 把雷达端 TX/RX 两根线拔下来短接在一起时，rx/s 应为 ~72（自己发的回环）→ 说明 ESP 的 TX/RX 与线都通
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};
static const char PROBE[] = "LIDAR-LOOPBACK-PROBE-0123456789-LIDAR-LOOPBACK-PROBE-0123456789";
static uint32_t lastPrint = 0, lastCmd = 0, lastProbe = 0, rxCnt = 0, rxTotal = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("DIAG7 boot: UART0 RX=20 TX=21");
  Serial0.begin(230400, SERIAL_8N1, 20, 21);
}

void loop() {
  while (Serial0.available()) { Serial0.read(); rxCnt++; rxTotal++; }
  if (millis() - lastCmd > 500) {
    lastCmd = millis();
    Serial0.write(START_CMD, 8);
  }
  if (millis() - lastProbe > 1000) {
    lastProbe = millis();
    Serial0.write((const uint8_t *)PROBE, strlen(PROBE));
  }
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.print("rx/s="); Serial.print(rxCnt);
    Serial.print(" total="); Serial.println(rxTotal);
    rxCnt = 0;
  }
  delay(2);
}
