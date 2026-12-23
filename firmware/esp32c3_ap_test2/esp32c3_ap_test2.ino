// 纯 AP 自检 v2：热点 ESPTEST 固定开在信道 6，每 6 s 循环切换发射功率 8.5 → 19.5 dBm
// 用来观察是否有某个功率档能被 PC/路由器扫到
#include <WiFi.h>

static const wifi_power_t PWRS[] = {
  WIFI_POWER_8_5dBm, WIFI_POWER_11dBm, WIFI_POWER_13dBm, WIFI_POWER_15dBm, WIFI_POWER_17dBm, WIFI_POWER_19_5dBm
};
static const int NP = sizeof(PWRS) / sizeof(PWRS[0]);
static int idx = 99;
static uint32_t t = 0;

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nAP-TEST2 boot");
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  bool ok = WiFi.softAP("ESPTEST", "12345678", 6);
  bool p = WiFi.setTxPower(PWRS[0]);
  Serial.printf("softAP=%d ip=%s setTxPower=%d dbm_raw=%d\n", (int)ok, WiFi.softAPIP().toString().c_str(), (int)p, (int)WiFi.getTxPower());
  t = millis();
}

void loop() {
  if (millis() - t > 6000) {
    t = millis();
    idx = (idx + 1) % NP;
    bool p = WiFi.setTxPower(PWRS[idx]);
    Serial.printf("power idx=%d set=%d dbm_raw=%d stations=%d\n", idx, (int)p, (int)WiFi.getTxPower(), WiFi.softAPgetStationNum());
  }
  delay(5);
}
