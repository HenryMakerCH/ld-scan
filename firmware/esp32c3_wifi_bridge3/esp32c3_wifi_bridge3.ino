// ESP32-C3 SuperMini · 雷达 WiFi 桥
// 连接 WiFi (你的 2.4G SSID)，固定 IP 192.168.1.101，TCP 服务端口 8889：
//   - 上电自动连接 WiFi，连不上每 5 s 重试
//   - TCP 客户端连上后：把雷达 47 字节帧流原样推送；客户端发来的字节原样转发给雷达（A0 启动 / A1 暂停 / A2 设转速）
//   - 雷达上电不自转：1.5 s 没输出且上游没要求暂停时自动补发启动命令
//   - 调试日志走 USB CDC（115200），不占用雷达 UART
// 接线：雷达 TX -> GPIO20，雷达 RX -> GPIO21，5V -> 5V 脚，GND 共地

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <lwip/sockets.h>
#include <ArduinoOTA.h>
#include <Preferences.h>

static const int PIN_RX = 20;      // ESP 收 <- 雷达 TX
static const int PIN_TX = 21;      // ESP 发 -> 雷达 RX
static const uint32_t LIDAR_BAUD = 230400;
static const uint8_t START_CMD[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};

// ================= 步进电机 (TMC2209)：STEP=GPIO0, DIR=GPIO1, EN=GPIO3（EN 低电平使能） =================
static const int PIN_STEP = 0;
static const int PIN_DIR = 1;
static const int PIN_EN = 3;
static const int32_t STEPS_PER_REV = 3200;   // TMC2209 MS1/MS2 都接 3V3 = 1/16 细分: 200*16
static const float ST_ACC = 1500.0f;         // 加速度 步/s²（3500→ 设太大启停会有冲击声，调柔和些）

// ================= 磁编码器 AS5600（I2C：SDA=GPIO4, SCL=GPIO5；DIR 接地） =================
static const int PIN_ENC_SDA = 4;
static const int PIN_ENC_SCL = 5;
static const uint8_t ENC_ADDR = 0x36;
static bool encOk = false;
static uint16_t encRaw = 0;        // 12 位原始角 0..4095 → 0..360°
static uint8_t encSt = 0;          // STATUS: bit5 MD(有磁铁) bit4 ML(太弱) bit3 MH(太强)
static uint32_t lastEncMs = 0, lastEncTxMs = 0;

static bool encRead() {
  Wire.beginTransmission(ENC_ADDR);
  Wire.write(0x0C);                                   // RAW_ANGLE 高/低字节
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)ENC_ADDR, 2) != 2) return false;
  uint8_t hi = (uint8_t)Wire.read(), lo = (uint8_t)Wire.read();
  encRaw = (uint16_t)(((hi & 0x0F) << 8) | lo);
  static uint32_t lastSt = 0;                         // 顺带每 100 ms 读 STATUS
  if (millis() - lastSt > 100) {
    lastSt = millis();
    Wire.beginTransmission(ENC_ADDR); Wire.write(0x0B); Wire.endTransmission(false);
    if (Wire.requestFrom((int)ENC_ADDR, 1) == 1) encSt = (uint8_t)Wire.read();
  }
  return true;
}

// 帧边界跟踪：#ENC 文本行只插在完整帧之后（插在帧中间会害 PC 丢一整帧）
static int encFpos = 0;

static int32_t stPos = 0;                    // 当前步数（相对零点）
static int32_t stTarget = 0;                 // 目标步数
static float stSpeed = 0;                    // 当前速度 步/s
static uint32_t stSpeedMax = 800;            // 最大速度 步/s
static uint32_t stNextUs = 0;                // 下一步的时刻（micros）
static uint32_t stStartMs = 0;               // 本次移动开始时刻（millis）
static bool stEnabled = false;
static bool stMoving = false;

static const char *WIFI_SSID = "YOUR_WIFI_SSID";      // ← 改成你的 2.4G Wi-Fi 名
static const char *WIFI_PASS = "YOUR_WIFI_PASSWORD"; // ← 改成你的 Wi-Fi 密码
static const IPAddress STATIC_IP(192, 168, 1, 101);
static const IPAddress GATEWAY(192, 168, 1, 1);
static const IPAddress SUBNET(255, 255, 255, 0);
static const IPAddress DNS1(192, 168, 1, 1);
static const uint16_t TCP_PORT = 8889;

// WiFi 发射功率：扫描/连接阶段用低功率（19.5dBm 档扫不到/连不上 AP），连上后切高功率加强上行
static const wifi_power_t TXP_CONNECT = WIFI_POWER_8_5dBm;
static const wifi_power_t TXP_RUN = WIFI_POWER_19_5dBm;
// 安全锁：若切高功率导致 brownout 反复重启，NVS 里的 bootTries 会累加，>3 次就停在低功率不再切
static Preferences prefs;
static uint8_t bootTries = 0;
static uint32_t connSinceMs = 0;
static bool highPowerOn = false;

static WiFiServer server(TCP_PORT);
static const int MAX_CLIENTS = 4;
static WiFiClient clients[MAX_CLIENTS];

static uint32_t lastFromLidar = 0;
static uint32_t lastCmd = 0;
static uint32_t lastWifiTry = 0;
static uint32_t lastLog = 0;
static uint32_t rxTotal = 0, txTotal = 0;

static void forwardToClients(const uint8_t *b, int n) {
  if (n <= 0) return;
  for (int i = 0; i < MAX_CLIENTS; i++) {
    if (!clients[i]) continue;
    if (!clients[i].connected()) { clients[i].stop(); continue; }
    int w = clients[i].write(b, n);
    if (w != n) { clients[i].stop(); Serial.print("client dropped #"); Serial.println(i); }
    else txTotal += n;
  }
}

// ================= 雷达字节环形缓冲 =================
// 以前：loop 里直接 clients[i].write() → Wi-Fi 一堵就卡 0.3-0.4 s，单线程读不到 UART → 缓冲溢出丢帧
// 现在：UART 始终读进 ring（16 KB ≈ 0.7 s 数据），再用非阻塞 lwip_send 往 socket 推（发不动就先留着）
static const int RING_SZ = 32768;   // 32 KB ≈ 1.6 s 数据（实测遇到 ~1.2 s 的 Wi-Fi 停顿，16 KB 不够）
static uint8_t ringBuf[RING_SZ];
static int ringHead = 0, ringTail = 0;
static uint32_t ringLost = 0;

static inline int ringAvail() { int a = ringHead - ringTail; if (a < 0) a += RING_SZ; return a; }
static inline int ringFree() { return RING_SZ - 1 - ringAvail(); }
static inline void ringPush(uint8_t b) { ringBuf[ringHead] = b; if (++ringHead >= RING_SZ) ringHead = 0; }
static inline void ringDrop(int n) { ringTail += n; if (ringTail >= RING_SZ) ringTail -= RING_SZ; }

static uint8_t pendBuf[1024];            // 已插好 #ENC 的待发字节
static int pendLen = 0, pendPos = 0;

static int pickClient() {
  for (int i = 0; i < MAX_CLIENTS; i++) {
    if (!clients[i]) continue;
    if (!clients[i].connected()) { clients[i].stop(); continue; }
    return i;
  }
  return -1;
}

static void flushPend(int fd) {
  while (pendPos < pendLen) {
    int w = (int)lwip_send(fd, pendBuf + pendPos, pendLen - pendPos, MSG_DONTWAIT);
    if (w <= 0) break;                   // EAGAIN：发送缓冲满了，下一轮再发
    pendPos += w;
    txTotal += w;
  }
  if (pendPos >= pendLen) { pendPos = pendLen = 0; }
}

static void drainRingToClients(uint32_t now) {
  (void)now;
  int idx = pickClient();
  if (idx < 0) { ringTail = ringHead; return; }   // 没有客户端：丢掉旧数据，免得连上时先吐一堆过期帧
  int fd = clients[idx].fd();
  if (fd < 0) return;
  flushPend(fd);
  if (pendPos < pendLen) return;         // 上一批还没发完 → 先别动 ring
  int n = ringAvail();
  if (n <= 0) return;
  if (n > (int)sizeof(pendBuf)) n = sizeof(pendBuf);
  int n1 = n < (RING_SZ - ringTail) ? n : (RING_SZ - ringTail);
  memcpy(pendBuf, ringBuf + ringTail, n1);
  if (n > n1) memcpy(pendBuf + n1, ringBuf, n - n1);
  pendPos = 0; pendLen = n;
  ringDrop(n);
  flushPend(fd);
}
static bool autoStart = false;   // 上电不自动启动雷达（等上位机发 54 A0；收到 0xA0 会置回 true）
static bool serverStarted = false;
static bool wasConnected = false;

static void onWifiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_CONNECTED) {
    Serial.println("STA connected (associated)");
  } else if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    Serial.print("STA disconnected reason="); Serial.println((int)info.wifi_sta_disconnected.reason);
  } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
    Serial.print("GOT_IP "); Serial.println(IPAddress(info.got_ip.ip_info.ip.addr));
  }
}

// 连接 WiFi：路由器是 WPA2/WPA3 混合(sae-mixed, sae_pwe=2 仅 H2E)。Arduino 默认把 sae_pwe_h2e 留成
// UNSPECIFIED，可能按 H&P 试 SAE，被 AP 忽略 → AUTH_EXPIRE(2)。这里显式设成 BOTH，两种派生都支持。
static void startConnect() {
  static const uint8_t BSSID[6] = {0, 0, 0, 0, 0, 0};   // 可选：路由器 2.4G BSSID（填了可加速/稳定连接，全 0 则不用）
  bool haveBssid = BSSID[0] | BSSID[1] | BSSID[2] | BSSID[3] | BSSID[4] | BSSID[5];
  if (haveBssid) WiFi.begin(WIFI_SSID, WIFI_PASS, 9, BSSID, false);   // 钉死信道 9 + BSSID，跳过扫描选择
  else WiFi.begin(WIFI_SSID, WIFI_PASS);
  wifi_config_t wc;
  if (esp_wifi_get_config(WIFI_IF_STA, &wc) == ESP_OK) {
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    wc.sta.pmf_cfg.capable = true;
    wc.sta.pmf_cfg.required = false;
    esp_err_t e = esp_wifi_set_config(WIFI_IF_STA, &wc);
    Serial.printf("cfg err=%d sae_pwe=%d authmode=%d pmf=%d/%d\n", (int)e, (int)wc.sta.sae_pwe_h2e,
                  (int)wc.sta.threshold.authmode, (int)wc.sta.pmf_cfg.capable, (int)wc.sta.pmf_cfg.required);
  }
  esp_err_t e2 = esp_wifi_connect();
  Serial.printf("connect err=%d\n", (int)e2);
}

// 与雷达同款 CRC8（多项式 0x4D，初值 0）
static uint8_t crc8b(const uint8_t *d, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int bit = 0; bit < 8; bit++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x4D) : (uint8_t)(c << 1);
  }
  return c;
}

// 广播一行文本到所有 TCP 客户端（PC 端解析器只认 0x54 0x2C 的帧，会跳过这些 ASCII）
static void broadcastText(const char *s) {
  for (int i = 0; i < MAX_CLIENTS; i++) {
    if (clients[i] && clients[i].connected()) clients[i].print(s);
  }
}

static void stepperEnable(bool on) {
  stEnabled = on;
  digitalWrite(PIN_EN, on ? LOW : HIGH);
}

// 非阻塞版步进：loop() 每次调用到点才发一拍脉冲 —— 转动全程 TCP/串口转发照常进行
// （旧阻塞版整段移动期间 WiFi 不转发，雷达 UART 溢出丢帧 → 连续扫场采不到数据）
static void stepperFinish() {
  stMoving = false;
  stSpeed = 0;
  char msg[96];
  snprintf(msg, sizeof(msg), "#STEP done pos=%ld target=%ld ms=%lu\n",
           (long)stPos, (long)stTarget, (unsigned long)(millis() - stStartMs));
  Serial.print(msg);
  broadcastText(msg);
}

static void stepperTick() {
  if (!stMoving || !stEnabled) return;
  int32_t d = stTarget - stPos;
  if (d == 0) { stepperFinish(); return; }
  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - stNextUs) < 0) return;            // 还没到下一拍
  int32_t rem = d < 0 ? -d : d;
  float dt = stSpeed > 0 ? (1.0f / stSpeed) : 0.02f;
  stSpeed += ST_ACC * dt;
  float vdec = sqrtf(2.0f * ST_ACC * (float)rem);
  float v = stSpeed;
  if (v > (float)stSpeedMax) v = (float)stSpeedMax;
  if (v > vdec) v = vdec;
  if (v < 4.0f) v = 4.0f;
  uint32_t intervalUs = (uint32_t)(1000000.0f / v);
  digitalWrite(PIN_DIR, d > 0 ? HIGH : LOW);
  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(3);
  digitalWrite(PIN_STEP, LOW);
  stPos += (d > 0) ? 1 : -1;
  stNextUs += intervalUs;
  if ((int32_t)(micros() - stNextUs) > 2000) stNextUs = micros();   // 落后 >2 ms 就重新对齐
  if (stPos == stTarget) stepperFinish();
}

// 步进控制帧（8 字节，同雷达帧长）：F0 <op> <int32 LE value> <speed/25> <crc8>
// op: 0x10 相对移动  0x11 绝对移动  0x12 使能(1/0)  0x13 设零点  0x14 查询状态
static void stepperHandleFrame(const uint8_t *f) {
  char msg[96];
  if (crc8b(f, 7) != f[7]) { broadcastText("#STEP err crc\n"); return; }
  uint8_t op = f[1];
  int32_t v = (int32_t)((uint32_t)f[2] | ((uint32_t)f[3] << 8) | ((uint32_t)f[4] << 16) | ((uint32_t)f[5] << 24));
  uint8_t sp = f[6];
  if (sp >= 1) stSpeedMax = (uint32_t)sp * 5;   // 5..1275 步/s（更细：慢速扫场每 0.25° 能转满 1 圈雷达）
  switch (op) {
    case 0x10:
      if (!stEnabled) stepperEnable(true);
      stTarget = stPos + v;
      stMoving = true; stNextUs = micros(); stSpeed = 0; stStartMs = millis();
      snprintf(msg, sizeof(msg), "#STEP move rel=%ld pos=%ld target=%ld vmax=%lu\n",
               (long)v, (long)stPos, (long)stTarget, (unsigned long)stSpeedMax);
      break;
    case 0x11:
      if (!stEnabled) stepperEnable(true);
      stTarget = v;
      stMoving = true; stNextUs = micros(); stSpeed = 0; stStartMs = millis();
      snprintf(msg, sizeof(msg), "#STEP move abs=%ld pos=%ld vmax=%lu\n",
               (long)v, (long)stPos, (unsigned long)stSpeedMax);
      break;
    case 0x12:
      stepperEnable(v != 0);
      snprintf(msg, sizeof(msg), "#STEP en=%d\n", (int)stEnabled);
      break;
    case 0x13:
      stPos = 0; stTarget = 0; stMoving = false;
      snprintf(msg, sizeof(msg), "#STEP zero\n");
      break;
    case 0x14:
      snprintf(msg, sizeof(msg), "#STEP status pos=%ld target=%ld moving=%d en=%d sprev=%ld vmax=%lu\n",
               (long)stPos, (long)stTarget, (int)stMoving, (int)stEnabled, (long)STEPS_PER_REV,
               (unsigned long)stSpeedMax);
      break;
    default:
      snprintf(msg, sizeof(msg), "#STEP bad-op=%d\n", (int)op);
  }
  Serial.print(msg);
  broadcastText(msg);
}

// 上游字节流解析：0x54 开头 = 雷达 8 字节命令（转发 UART）；0xF0 开头 = 步进控制帧（本地处理）；其余丢弃
static uint8_t hostBuf[24];
static uint8_t hostLen = 0;

static void handleHostByte(uint8_t b, uint32_t now) {
  if (hostLen >= sizeof(hostBuf)) hostLen = 0;      // 防御：异常堆积
  hostBuf[hostLen++] = b;
  while (hostLen > 0) {
    uint8_t head = hostBuf[0];
    if (head != 0x54 && head != 0xF0) {              // 不是帧头 → 丢 1 字节
      memmove(hostBuf, hostBuf + 1, hostLen - 1);
      hostLen--;
      continue;
    }
    if (hostLen < 8) break;                          // 帧不完整，等下一批
    if (head == 0x54) {
      Serial0.write(hostBuf, 8);
      Serial0.flush();
      lastCmd = now;
      for (int i = 0; i < 8; i++) {                  // 54 A0=启动 54 A1=暂停
        if (hostBuf[i] == 0x54 && i + 1 < 8) {
          if (hostBuf[i + 1] == 0xA1) autoStart = false;
          else if (hostBuf[i + 1] == 0xA0) autoStart = true;
        }
      }
    } else {
      stepperHandleFrame(hostBuf);
    }
    memmove(hostBuf, hostBuf + 8, hostLen - 8);
    hostLen -= 8;
  }
}

// ================= OTA 在线烧录（ArduinoOTA，UDP 3232；分区表已有 otadata + app0/app1） =================
static const char *OTA_PASS = "ldscan";
static bool otaStarted = false;

static void otaBegin() {
  ArduinoOTA.setHostname("ld-lidar");
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    Serial.println("OTA start");
    stepperEnable(false);
    static const uint8_t SCMD[8] = {0x54, 0xA1, 0x04, 0x00, 0x00, 0x00, 0x00, 0x4A};  // 停雷达，腾带宽
    Serial0.write(SCMD, 8);
  });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    static unsigned int lastPct = 0;
    unsigned int pct = t ? p * 100 / t : 0;
    if (pct >= lastPct + 10) { lastPct = pct; Serial.printf("OTA %u%%\n", pct); }
  });
  ArduinoOTA.onEnd([]() { Serial.println("OTA done"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error %u\n", (unsigned)e); });
  ArduinoOTA.begin();
  otaStarted = true;
  Serial.println("OTA ready (udp 3232)");
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("WIFI-BRIDGE boot");
  prefs.begin("ldscan", false);
  bootTries = prefs.getUChar("bt", 0) + 1;
  prefs.putUChar("bt", bootTries);
  Serial.print("bootTries="); Serial.println(bootTries);
  pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT); digitalWrite(PIN_DIR, LOW);
  pinMode(PIN_EN, OUTPUT); digitalWrite(PIN_EN, HIGH);   // 默认关励磁, 收到移动/使能指令再开
  esp_log_level_set("wifi", ESP_LOG_DEBUG);
  esp_log_level_set("wpa", ESP_LOG_DEBUG);
  esp_log_level_set("wpa_supplicant", ESP_LOG_DEBUG);
  Serial0.begin(LIDAR_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
  Wire.begin(PIN_ENC_SDA, PIN_ENC_SCL, 100000);        // AS5600 @100 kHz
  Wire.setTimeOut(20);

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.onEvent(onWifiEvent);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);                       // 关省电，减小转发延迟
  WiFi.setTxPower(TXP_CONNECT);               // 连接期低功率；连上后在 loop 里切 TXP_RUN
  WiFi.setHostname("ld-lidar");
  WiFi.config(STATIC_IP, GATEWAY, SUBNET, DNS1);

  // 开机扫一遍 2.4GHz 网络（ESP32-C3 只支持 2.4G），确认 SSID 可见并打印信号强度
  int n = WiFi.scanNetworks();
  Serial.print("scan: found "); Serial.print(n); Serial.println(" networks");
  for (int i = 0; i < n; i++) {
    Serial.print("  ["); Serial.print(i); Serial.print("] ");
    Serial.print(WiFi.SSID(i)); Serial.print(" ch="); Serial.print(WiFi.channel(i));
    Serial.print(" rssi="); Serial.print(WiFi.RSSI(i));
    Serial.print(" enc="); Serial.println((int)WiFi.encryptionType(i));
  }
  WiFi.scanDelete();

  startConnect();
  lastWifiTry = millis();
  Serial.print("WiFi connecting to "); Serial.println(WIFI_SSID);
}

void loop() {
  uint32_t now = millis();

  if (otaStarted) ArduinoOTA.handle();

  // ---- WiFi 状态机 ----
  if (WiFi.status() == WL_CONNECTED) {
    if (!wasConnected) {
      wasConnected = true;
      Serial.print("WiFi connected, IP="); Serial.println(WiFi.localIP());
      Serial.print("RSSI="); Serial.println(WiFi.RSSI());
      server.begin();
      server.setNoDelay(true);
      serverStarted = true;
      Serial.print("TCP server on port "); Serial.println(TCP_PORT);
      connSinceMs = now;
      if (bootTries <= 3) {
        WiFi.setTxPower(TXP_RUN);                // 连上了 → 切高功率（连接期一直用 8.5dBm）
        highPowerOn = true;
        Serial.print("txpower -> "); Serial.print(WiFi.getTxPower() * 0.25, 1); Serial.println(" dBm");
      } else {
        Serial.println("safe mode: stay 8.5dBm (too many reboots)");
      }
      if (!otaStarted) otaBegin();
    }
  } else {
    if (wasConnected) {
      wasConnected = false;
      serverStarted = false;
      Serial.println("WiFi lost, reconnecting...");
      WiFi.setTxPower(TXP_CONNECT);              // 掉线 → 回到低功率再连
    }
    if (now - lastWifiTry > 10000) {
      lastWifiTry = now;
      Serial.print("WiFi retry, status="); Serial.println((int)WiFi.status());
      WiFi.config(STATIC_IP, GATEWAY, SUBNET, DNS1);
      startConnect();
    }
  }

  // ---- 接受新 TCP 客户端 ----
  if (serverStarted) {
    WiFiClient nc = server.accept();
    if (nc) {
      // 单客户端模式：新连接顶掉旧连接（死连接不会占住发送口）
      for (int i = 1; i < MAX_CLIENTS; i++) { if (clients[i]) { clients[i].stop(); clients[i] = WiFiClient(); } }
      if (clients[0] && clients[0].connected()) clients[0].stop();
      clients[0] = nc;
      clients[0].setNoDelay(true);
      pendPos = pendLen = 0;
      ringTail = ringHead;             // 清掉连接前的旧字节
      Serial.println("client connected #0");
    }
  }

  // ---- 磁编码器（每 5 ms 读一次） ----
  if (now - lastEncMs >= 5) { lastEncMs = now; encOk = encRead(); }

  // ---- 雷达 UART -> 环形缓冲（始终读；#ENC 在输入侧按帧边界塞进 ring → 编码器值和采样时刻对应）
  while (Serial0.available()) {
    uint8_t b = (uint8_t)Serial0.read();
    if (ringFree() <= 0) { ringLost++; continue; }   // ring 满了才丢
    ringPush(b);
    lastFromLidar = now;
    rxTotal++;
    if (encFpos == 0) { if (b == 0x54) encFpos = 1; }
    else if (encFpos == 1) { if (b == 0x2C) encFpos = 2; else encFpos = (b == 0x54) ? 1 : 0; }
    else if (++encFpos >= 47) {
      encFpos = 0;
      if (now - lastEncTxMs >= 5) {                  // #ENC <raw12> <status> <ok>
        lastEncTxMs = now;
        char em[40];
        int l = snprintf(em, sizeof(em), "#ENC %u %u %d\n", (unsigned)encRaw, (unsigned)encSt, encOk ? 1 : 0);
        if (l > 0 && ringFree() >= l) for (int k = 0; k < l; k++) ringPush((uint8_t)em[k]);
      }
    }
  }
  drainRingToClients(now);

  // ---- TCP 客户端 -> 雷达指令 / 步进控制帧 ----
  for (int i = 0; i < MAX_CLIENTS; i++) {
    if (!clients[i] || !clients[i].connected()) continue;
    int avail = clients[i].available();
    while (avail-- > 0) {
      int c = clients[i].read();
      if (c < 0) break;
      handleHostByte((uint8_t)c, now);
    }
  }

  // ---- 步进电机 ----
  stepperTick();

  // ---- 上电不自转：长时间没数据就补发启动命令 ----
  if (autoStart && now - lastFromLidar > 1500 && now - lastCmd > 1000) {
    Serial0.write(START_CMD, sizeof(START_CMD));
    lastCmd = now;
  }

  // ---- 稳定连接 60 s → 清 NVS 重启计数 ----
  if (wasConnected && bootTries > 0 && now - connSinceMs > 60000) {
    bootTries = 0;
    prefs.putUChar("bt", 0);
    Serial.println("bootTries reset (60s stable)");
  }

  // ---- 调试日志 ----
  if (now - lastLog > 2000) {
    int conn = 0;
    for (int i = 0; i < MAX_CLIENTS; i++) if (clients[i] && clients[i].connected()) conn++;
    Serial.print("wifi="); Serial.print(WiFi.status() == WL_CONNECTED ? "up" : "down");
    Serial.print(" ip="); Serial.print(WiFi.localIP());
    Serial.print(" clients="); Serial.print(conn);
    Serial.print(" rssi="); Serial.print(WiFi.RSSI());
    Serial.print(" txp="); Serial.print(WiFi.getTxPower() * 0.25, 1);
    Serial.print(" rx="); Serial.print(rxTotal);
    Serial.print(" tx="); Serial.print(txTotal);
    Serial.print(" lost="); Serial.print(ringLost);
    Serial.print(" ring="); Serial.println(ringAvail());
    lastLog = now;
  }

  delayMicroseconds(150);
  static uint8_t ycount = 0;
  if (++ycount >= 300) { ycount = 0; delay(1); }   // 周期性让出 CPU（WDT/系统任务）
}
