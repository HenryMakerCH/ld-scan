// 诊断固件 v5：判断雷达 TX 线（接 ESP GPIO20）是否真的接着且带电
// 原理：UART 空闲时 TX 线应为高电平(3.3V)。开内部下拉还读到 1 => 外部确实驱动高 => 线通且雷达有电；
//       下拉读到 0、上拉读到 1 => 线悬空 / 雷达没电。
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};
static uint32_t lastPrint = 0, rxCnt = 0;
static int lastRx20 = -1, lastRx21 = -1;

static int probePin(int pin) {
  // 返回: 2=下拉时高(外部驱动高) 1=悬空(下拉低/上拉高) 0=下拉低且上拉低(外部驱动低)
  pinMode(pin, INPUT_PULLDOWN);
  delay(5);
  int d = digitalRead(pin);
  pinMode(pin, INPUT_PULLUP);
  delay(5);
  int u = digitalRead(pin);
  if (d == 1) return 2;
  if (u == 1) return 1;
  return 0;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("DIAG5 boot");
  lastRx20 = probePin(20);
  lastRx21 = probePin(21);
  Serial.print("pin20(GPIO20) state="); Serial.print(lastRx20);
  Serial.print("  pin21(GPIO21) state="); Serial.println(lastRx21);
  Serial1.begin(230400, SERIAL_8N1, 20, 21);
}

void loop() {
  while (Serial1.available()) { Serial1.read(); rxCnt++; }
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.print("rx/s="); Serial.print(rxCnt);
    Serial.print(" pin20="); Serial.print(probePin(20));
    Serial.print(" pin21="); Serial.println(probePin(21));
    rxCnt = 0;
    Serial1.begin(230400, SERIAL_8N1, 20, 21);
    Serial1.write(START_CMD, 8);
    Serial1.flush();
  }
  delay(2);
}
