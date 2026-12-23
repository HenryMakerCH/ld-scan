// 诊断固件 v4：交替两种引脚接法，每 5 s 切换；每相位打印收到的第一个突发字节（十六进制）
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};

static int phase = 0;
static uint32_t phaseStart = 0, rxPhase = 0, rxTotal = 0, lastCmd = 0, lastPrint = 0;
static const int RXS[2] = {20, 21};
static const int TXS[2] = {21, 20};
static uint8_t head[24];
static int headLen = 0;

static void startPhase(int p) {
  Serial0.end();
  delay(20);
  Serial0.begin(230400, SERIAL_8N1, RXS[p], TXS[p]);
  rxPhase = 0; headLen = 0;
  phaseStart = millis(); lastCmd = 0;
  Serial.print("\n== phase "); Serial.print(p);
  Serial.print(" RX=GPIO"); Serial.print(RXS[p]);
  Serial.print(" TX=GPIO"); Serial.println(TXS[p]);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("DIAG4 boot");
  startPhase(0);
}

void loop() {
  while (Serial0.available()) {
    uint8_t c = (uint8_t)Serial0.read();
    rxPhase++; rxTotal++;
    if (headLen < sizeof(head)) head[headLen++] = c;
  }
  if (millis() - lastCmd > 500) {
    lastCmd = millis();
    Serial0.write(START_CMD, 8);
    Serial0.flush();
  }
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.print("rx/s="); Serial.print(rxPhase);
    Serial.print(" total="); Serial.print(rxTotal);
    if (headLen) {
      Serial.print(" head=");
      for (int i = 0; i < headLen; i++) { if (head[i] < 16) Serial.print('0'); Serial.print(head[i], HEX); Serial.print(' '); }
    }
    Serial.println();
  }
  if (millis() - phaseStart > 5000) {
    phase ^= 1;
    startPhase(phase);
  }
  delay(2);
}
