// 纯 AP 自检：只开热点，不做任何 STA 连接。PC/路由器扫到 "ESPTEST" 就说明发射正常。
#include <WiFi.h>

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nAP-TEST boot");
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  bool ok = WiFi.softAP("ESPTEST", "12345678", 6);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.printf("softAP=%d ip=%s tx=%d\n", (int)ok, WiFi.softAPIP().toString().c_str(), (int)WiFi.getTxPower());
}

void loop() {
  static uint32_t t = 0;
  if (millis() - t > 3000) {
    t = millis();
    Serial.printf("stations=%d\n", WiFi.softAPgetStationNum());
  }
  delay(5);
}
