// 诊断固件 v2：先做 UART 自环（RX 引脚 = TX 引脚，写什么读什么），再监测外部 UART 输入
#include <Arduino.h>

static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};
static const int PIN_A = 20, PIN_B = 21;
static uint32_t lastPrint = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("DIAG2 boot");

  // 自环测试：RX=TX=PIN_A
  Serial1.begin(230400, SERIAL_8N1, PIN_A, PIN_A);
  delay(50);
  while (Serial1.available()) Serial1.read();
  Serial1.write((const uint8_t *)"LOOP", 4);
  Serial1.flush();
  delay(30);
  int loop = 0;
  while (Serial1.available()) { Serial1.read(); loop++; }
  Serial.print("loopback(PIN "); Serial.print(PIN_A); Serial.print(") got="); Serial.println(loop);
  Serial1.end();

  // 正常接法：RX=PIN_A(20), TX=PIN_B(21)
  Serial1.begin(230400, SERIAL_8N1, PIN_A, PIN_B);
  Serial.println("listening: RX=20 TX=21");
}

static uint32_t rxThisSec = 0, rxTotal = 0;
void loop() {
  while (Serial1.available()) { Serial1.read(); rxThisSec++; rxTotal++; }
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("rx/s="); Serial.print(rxThisSec);
    Serial.print(" total="); Serial.println(rxTotal);
    rxThisSec = 0;
    Serial1.write(START_CMD, 8); Serial1.flush();
  }
  delay(2);
}
