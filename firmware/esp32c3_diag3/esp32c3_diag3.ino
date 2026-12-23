// 诊断固件 v3：自动交替测试两种引脚接法（UART0），每 4 秒切换一次并打印收到字节数
// 这样不用重新烧录就能看出到底哪种接线（RX=20/TX=21 还是 RX=21/TX=20）有数据
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};

static int phase = 0;
static uint32_t phaseStart = 0, rxPhase = 0, rxTotal = 0, lastCmd = 0, lastPrint = 0;
static const int RXS[2] = {20, 21};
static const int TXS[2] = {21, 20};

static void startPhase(int p) {
  Serial0.end();
  delay(20);
  Serial0.begin(230400, SERIAL_8N1, RXS[p], TXS[p]);
  rxPhase = 0;
  phaseStart = millis();
  lastCmd = 0;
  Serial.print("\n== phase "); Serial.print(p);
  Serial.print(" RX=GPIO"); Serial.print(RXS[p]);
  Serial.print(" TX=GPIO"); Serial.println(TXS[p]);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("DIAG3 boot");
  startPhase(0);
}

void loop() {
  while (Serial0.available()) { Serial0.read(); rxPhase++; rxTotal++; }

  // 每 500 ms 发一次启动命令
  if (millis() - lastCmd > 500) {
    lastCmd = millis();
    Serial0.write(START_CMD, 8);
    Serial0.flush();
  }
  // 每 1 s 打印一次
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.print("rx/s="); Serial.print(rxPhase);
    Serial.print(" total="); Serial.println(rxTotal);
  }
  // 每 4 s 换相位
  if (millis() - phaseStart > 4000) {
    phase ^= 1;
    startPhase(phase);
  }
  delay(2);
}
