// 诊断固件 v6：改用 UART0（Serial0）默认脚 GPIO20(RX)/GPIO21(TX)，不用 UART1 的引脚重映射
// 目的：排除“UART1 引脚映射在 C3 上不对”的可能
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};
static uint32_t lastPrint = 0, lastCmd = 0, rxCnt = 0, rxTotal = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("DIAG6 boot: UART0 default pins (RX=20 TX=21)");
  Serial0.begin(230400, SERIAL_8N1, 20, 21);
  delay(50);
  Serial0.write(START_CMD, 8);
  Serial0.flush();
}

void loop() {
  while (Serial0.available()) { Serial0.read(); rxCnt++; rxTotal++; }
  if (millis() - lastCmd > 500) {
    lastCmd = millis();
    Serial0.write(START_CMD, 8);
    Serial0.flush();
  }
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.print("rx/s="); Serial.print(rxCnt);
    Serial.print(" total="); Serial.println(rxTotal);
    rxCnt = 0;
  }
  delay(2);
}
