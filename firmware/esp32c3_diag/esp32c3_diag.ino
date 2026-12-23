// 诊断固件：每 1 s 打印 UART 收到的字节数 + 前几个字节十六进制
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};
static const int PIN_RX = 21;
static const int PIN_TX = 20;

static uint32_t rxTotal = 0, txCmd = 0, lastPrint = 0;
static uint32_t rxThisSec = 0;
static uint8_t head[16];
static int headLen = 0;

void setup() {
  Serial.begin(115200);
  Serial1.begin(230400, SERIAL_8N1, PIN_RX, PIN_TX);
  delay(300);
  Serial.println();
  Serial.print("DIAG boot rx_pin="); Serial.print(PIN_RX);
  Serial.print(" tx_pin="); Serial.println(PIN_TX);
  Serial1.write(START_CMD, 8); Serial1.flush(); txCmd++;
}

void loop() {
  while (Serial1.available()) {
    uint8_t c = (uint8_t)Serial1.read();
    rxTotal++; rxThisSec++;
    if (headLen < 16) head[headLen++] = c;
  }
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("rx/s="); Serial.print(rxThisSec);
    Serial.print(" total="); Serial.print(rxTotal);
    Serial.print(" head=");
    for (int i = 0; i < headLen; i++) { if (head[i] < 16) Serial.print('0'); Serial.print(head[i], HEX); Serial.print(' '); }
    Serial.println();
    rxThisSec = 0; headLen = 0;
    // 每秒补发启动命令
    Serial1.write(START_CMD, 8); Serial1.flush(); txCmd++;
  }
  delay(2);
}
