// PCAT PM2.5 (ESP32-S3 Smart-PCAT V.3.1.0) - PMS7003 x2 -> WiFi -> MQTT -> https://iot.pcat.in.th/PM2.5
// ใช้วัดเครื่องกรองอากาศ: เซนเซอร์ 1 = ขาเข้า, เซนเซอร์ 2 = ขาออก (แดชบอร์ดคำนวณ % การกรอง)
// เซนเซอร์ 1: ขา 21 / 47  (ทดสอบแล้ว: ESP รับที่ GPIO21, ส่งที่ GPIO47)
// เซนเซอร์ 2: ESP รับที่ GPIO39, ส่งที่ GPIO38 (ป้าย 38RX 39TX = ฝั่งเซนเซอร์)
//   ถ้าไม่มีข้อมูลเข้ามา 4 วินาที โปรแกรมจะสลับขา RX/TX ให้เองอัตโนมัติ (ไม่ต้องกังวลว่าป้ายเป็นฝั่งไหน)
// - ตั้งค่า: กดปุ่ม GPIO6 ค้างตอนบูต (~1 วินาที) หรือยังไม่เคยตั้ง WiFi / ต่อ WiFi ไม่ได้
//   -> AP "PCAT-PM25-<รหัสเครื่อง>" (ไม่มีรหัส) -> เปิด http://192.168.4.1
// - ทำงานปกติ: เปิด http://<IP เครื่อง> ดูค่าสด / ตั้งค่าได้เหมือนกัน
// - MQTT: <topic>/<devId>/data = เซนเซอร์ 1, <topic>/<devId>-2/data = เซนเซอร์ 2 (แดชบอร์ดแสดงเป็น 2 การ์ด)
//         <topic>/<devId>/status (online/offline, retained)
// - LED13 กะพริบเร็ว = โหมดตั้งค่า, ติดสั้น = ได้เฟรม PMS, WDT TPL5010 ที่ GPIO12

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <PubSubClient.h>

#define FW_VERSION "1.2.1"
#define LED_PIN      13
#define BUTTON_PIN   6
#define WDT_DONE_PIN 12
#define WIFI_TIMEOUT_MS 30000
#define AUTO_RESTART_MS 86400000UL   // รีเซ็ตตัวเองทุก 24 ชม. กันค้าง
#define NSENS 2

struct Pms {
  HardwareSerial* ser;
  uint8_t pinA, pinB;          // เริ่มต้น RX=pinA TX=pinB
  bool swapped;
  uint16_t v[13];              // ATM pm1,pm25,pm10 = v[3..5], CF1 = v[0..2], จำนวนอนุภาค v[6..11]
  bool have;
  uint32_t lastMs, frames, bad, startMs;
  uint32_t s1, s25, s10, n;    // สะสมเพื่อเฉลี่ย
  uint8_t buf[32];
  int idx;
};

HardwareSerial PMS1(1), PMS2(2);
Pms sens[NSENS] = {
  { &PMS1, 21, 47 },
  { &PMS2, 39, 38 },   // ตรวจด้วย pin_probe แล้ว: สัญญาณ PMS TX เข้าที่ GPIO39 -> ESP รับ 39 ส่ง 38
};

Preferences prefs;
WebServer server(80);
DNSServer dns;
WiFiClient netClient;
PubSubClient mqtt(netClient);

struct {
  String ssid, pass, devId, name;
  String mqttHost, mqttUser, mqttPass, mqttTopic;
  uint16_t mqttPort, interval;
} cfg;

bool configMode = false;
String apSsid;

String macId() {
  uint64_t mac = ESP.getEfuseMac();
  char id[7];
  sprintf(id, "%06X", (uint32_t)(mac >> 24) & 0xFFFFFF);
  return String(id);
}

void feedWatchdog() {
  digitalWrite(WDT_DONE_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(WDT_DONE_PIN, HIGH);
}

void loadConfig() {
  prefs.begin("pm25", true);
  cfg.ssid      = prefs.getString("ssid", "");
  cfg.pass      = prefs.getString("pass", "");
  cfg.devId     = prefs.getString("devId", "");
  cfg.name      = prefs.getString("name", "");
  cfg.mqttHost  = prefs.getString("mHost", "mqtt.aj-tay.com");
  cfg.mqttPort  = prefs.getUShort("mPort", 1883);
  cfg.mqttUser  = prefs.getString("mUser", "");
  cfg.mqttPass  = prefs.getString("mPass", "");
  cfg.mqttTopic = prefs.getString("mTopic", "PCAT_PM25");
  cfg.interval  = prefs.getUShort("intv", 60);
  for (int i = 0; i < NSENS; i++) sens[i].swapped = prefs.getBool(("sw" + String(i)).c_str(), false);
  prefs.end();
  if (cfg.devId.isEmpty()) cfg.devId = "PM" + macId();
  if (cfg.mqttTopic.isEmpty()) cfg.mqttTopic = "PCAT_PM25";
  if (cfg.interval < 10) cfg.interval = 10;
}

// ---------- PMS7003 ----------
void pmsBegin(Pms& p) {
  uint8_t rx = p.swapped ? p.pinB : p.pinA, tx = p.swapped ? p.pinA : p.pinB;
  p.ser->end();
  p.ser->begin(9600, SERIAL_8N1, rx, tx);
  p.idx = 0;
  p.startMs = millis();
  Serial.printf("PMS on RX=%u TX=%u\n", rx, tx);
}

bool pmsAlive(const Pms& p) { return p.have && millis() - p.lastMs < 10000; }

void pmsLoop(int i) {
  Pms& p = sens[i];
  static uint32_t ledOff = 0;
  while (p.ser->available()) {
    uint8_t b = p.ser->read();
    if (p.idx == 0 && b != 0x42) continue;
    if (p.idx == 1 && b != 0x4D) { p.idx = 0; continue; }
    p.buf[p.idx++] = b;
    if (p.idx < 32) continue;
    p.idx = 0;
    uint16_t sum = 0;
    for (int k = 0; k < 30; k++) sum += p.buf[k];
    if (sum != ((p.buf[30] << 8) | p.buf[31])) { p.bad++; continue; }
    for (int k = 0; k < 13; k++) p.v[k] = (p.buf[4 + k * 2] << 8) | p.buf[5 + k * 2];
    if (!p.have) {   // จำทิศทางขาที่ใช้ได้
      prefs.begin("pm25", false); prefs.putBool(("sw" + String(i)).c_str(), p.swapped); prefs.end();
    }
    p.have = true;
    p.lastMs = millis();
    p.frames++;
    p.s1 += p.v[3]; p.s25 += p.v[4]; p.s10 += p.v[5]; p.n++;
    if (!configMode) { digitalWrite(LED_PIN, HIGH); ledOff = millis() + 80; }
  }
  // ยังไม่เคยได้ข้อมูล -> สลับขาทุก 4 วินาที, เคยได้แล้วหายไป 30 วินาที -> ลองสลับด้วย
  uint32_t quiet = millis() - (p.have ? p.lastMs : p.startMs);
  if (quiet > (p.have ? 30000UL : 4000UL) && millis() - p.startMs > 4000) {
    p.swapped = !p.swapped;
    p.have = false;
    Serial.printf("PMS%d ไม่มีข้อมูล -> สลับขา ", i + 1);
    pmsBegin(p);
  }
  if (ledOff && (int32_t)(millis() - ledOff) > 0) { digitalWrite(LED_PIN, LOW); ledOff = 0; }
}

String sensDev(int i) { return i == 0 ? cfg.devId : cfg.devId + "-" + String(i + 1); }
const char* ROLE[NSENS] = {"in", "out"};            // เครื่องกรองอากาศ: เซนเซอร์ 1 = ขาเข้า, 2 = ขาออก
const char* ROLE_TH[NSENS] = {"ขาเข้า", "ขาออก"};
String sensName(int i) {
  String base = cfg.name.length() ? cfg.name : cfg.devId;
  return base + " " + ROLE_TH[i];
}

// ---------- MQTT ----------
String topic(const String& dev, const char* sub) { return cfg.mqttTopic + "/" + dev + "/" + sub; }

void mqttLoop() {
  if (cfg.mqttHost.isEmpty() || WiFi.status() != WL_CONNECTED) return;
  static uint32_t lastTry = 0;
  if (!mqtt.connected()) {
    if (millis() - lastTry < 5000 && lastTry) return;
    lastTry = millis();
    mqtt.setServer(cfg.mqttHost.c_str(), cfg.mqttPort);
    mqtt.setBufferSize(1024);
    String cid = "pm25-" + cfg.devId + "-" + String((uint32_t)esp_random(), HEX);
    String will = topic(cfg.devId, "status");
    if (mqtt.connect(cid.c_str(), cfg.mqttUser.c_str(), cfg.mqttPass.c_str(), will.c_str(), 0, true, "offline")) {
      mqtt.publish(will.c_str(), "online", true);
      Serial.println("MQTT connected");
    } else {
      Serial.printf("MQTT fail rc=%d\n", mqtt.state());
      return;
    }
  }
  mqtt.loop();
}

String dataJson(int i, bool avg) {
  Pms& p = sens[i];
  char b[700];
  float a1 = p.v[3], a25 = p.v[4], a10 = p.v[5];
  if (avg && p.n) { a1 = (float)p.s1 / p.n; a25 = (float)p.s25 / p.n; a10 = (float)p.s10 / p.n; }
  snprintf(b, sizeof(b),
           "{\"dev\":\"%s\",\"name\":\"%s\",\"pair\":\"%s\",\"pairName\":\"%s\",\"role\":\"%s\",\"sensor\":%d,\"fw\":\"%s\",\"pm1\":%.1f,\"pm25\":%.1f,\"pm10\":%.1f,"
           "\"cf1\":[%u,%u,%u],\"cnt\":[%u,%u,%u,%u,%u,%u],\"samples\":%u,\"rssi\":%d,\"ip\":\"%s\",\"up\":%lu}",
           sensDev(i).c_str(), sensName(i).c_str(), cfg.devId.c_str(),
           (cfg.name.length() ? cfg.name : cfg.devId).c_str(), ROLE[i], i + 1, FW_VERSION, a1, a25, a10,
           p.v[0], p.v[1], p.v[2], p.v[6], p.v[7], p.v[8], p.v[9], p.v[10], p.v[11],
           (unsigned)p.n, WiFi.RSSI(), WiFi.localIP().toString().c_str(), millis() / 1000);
  return String(b);
}

void publishLoop() {
  static uint32_t last = 0;
  if (millis() - last < (uint32_t)cfg.interval * 1000UL) return;
  last = millis();
  for (int i = 0; i < NSENS; i++) {
    Pms& p = sens[i];
    if (!pmsAlive(p) || p.n == 0) { Serial.printf("PMS%d ยังไม่มีข้อมูล\n", i + 1); continue; }
    String j = dataJson(i, true);
    Serial.println(j);
    if (mqtt.connected()) mqtt.publish(topic(sensDev(i), "data").c_str(), j.c_str());
    p.s1 = p.s25 = p.s10 = p.n = 0;
  }
}

// ---------- Web ----------
String htmlEscape(const String& s) {
  String o;
  for (char c : s) {
    if (c == '<') o += "&lt;"; else if (c == '>') o += "&gt;";
    else if (c == '"') o += "&quot;"; else if (c == '\'') o += "&#39;";
    else if (c == '&') o += "&amp;"; else o += c;
  }
  return o;
}

String inputRow(const char* label, const char* name, const String& val,
                const char* type = "text", const char* extra = "") {
  return String("<label>") + label + "</label><input name='" + name + "' type='" + type +
         "' value='" + htmlEscape(val) + "' " + extra + ">";
}

const char* CSS =
  "body{font-family:sans-serif;max-width:440px;margin:20px auto;padding:0 16px;color:#222}"
  "fieldset{border:1px solid #ccc;border-radius:8px;margin:12px 0;padding:8px 12px}"
  "legend{font-weight:bold;padding:0 6px}"
  "label{display:block;margin-top:6px;font-size:14px;color:#555}"
  "input,select,button{width:100%;padding:10px;margin:4px 0;box-sizing:border-box;font-size:16px}"
  "button{background:#0a7;color:#fff;border:0;border-radius:6px;margin-top:12px}"
  "small{color:#888}.big{font-size:38px;font-weight:bold}.row{display:flex;gap:10px}.row>div{flex:1}";

void handleRoot() {
  int n = configMode ? WiFi.scanNetworks() : 0;
  String opts;
  for (int i = 0; i < n; i++) {
    String s = htmlEscape(WiFi.SSID(i));
    opts += "<option value=\"" + s + "\">" + s + " (" + WiFi.RSSI(i) + " dBm)</option>";
  }
  String keep = "(เว้นว่าง = ใช้รหัสเดิม)";
  String page = String("<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>PCAT PM2.5 Setup</title><style>") + CSS + "</style></head><body>"
    "<h2>PCAT PM2.5 ตั้งค่า</h2><small>MAC ID: " + macId() + " | FW " FW_VERSION " | WiFi: " +
    (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("ไม่ได้เชื่อมต่อ")) +
    " | MQTT: " + (mqtt.connected() ? "OK" : "-") + "</small>";

  page += "<fieldset><legend>ค่าปัจจุบัน PM2.5 (µg/m³)</legend><div class='row'>";
  for (int i = 0; i < NSENS; i++) {
    Pms& p = sens[i];
    page += "<div><b>" + String(ROLE_TH[i]) + "</b><br>";
    if (pmsAlive(p))
      page += "<span class='big'>" + String(p.v[4]) + "</span><br><small>PM1 " + String(p.v[3]) + " · PM10 " + String(p.v[5]) + "</small>";
    else page += "<b style='color:#c00'>ไม่มีข้อมูล</b>";
    uint8_t rx = p.swapped ? p.pinB : p.pinA, tx = p.swapped ? p.pinA : p.pinB;
    page += "<br><small>RX" + String(rx) + "/TX" + String(tx) + " · ดี " + String(p.frames) + " เสีย " + String(p.bad) + "</small></div>";
  }
  page += "</div></fieldset>";

  page += "<form method='POST' action='/save'><fieldset><legend>เครื่อง</legend>";
  page += inputRow("รหัสเครื่อง (ใช้ใน MQTT, เซนเซอร์ 2 = รหัส-2)", "devId", cfg.devId, "text", "maxlength='22' required pattern='[A-Za-z0-9_-]+'");
  page += inputRow("ชื่อที่แสดงบนแดชบอร์ด (ต่อท้าย #1 / #2 ให้เอง)", "name", cfg.name, "text", "maxlength='36' placeholder='เช่น ห้อง 101'");
  page += inputRow("ส่งข้อมูลทุก (วินาที)", "intv", String(cfg.interval), "number", "min='10' max='3600'");
  page += "</fieldset><fieldset><legend>WiFi</legend>";
  if (configMode)
    page += "<label>เลือกเครือข่าย</label><select onchange=\"document.getElementById('s').value=this.value\">"
            "<option value=''>-- เลือก --</option>" + opts + "</select>";
  page += "<label>SSID</label><input id='s' name='ssid' value='" + htmlEscape(cfg.ssid) + "' required>"
          "<label>Password</label><input name='pass' type='password' placeholder='" +
          (cfg.pass.length() ? keep : String("")) + "'></fieldset>";
  page += "<fieldset><legend>Server / MQTT</legend>";
  page += inputRow("Host (เว้นว่าง = ไม่ใช้ MQTT)", "mHost", cfg.mqttHost);
  page += inputRow("Port", "mPort", String(cfg.mqttPort), "number", "min='1' max='65535'");
  page += inputRow("Username", "mUser", cfg.mqttUser);
  page += "<label>Password</label><input name='mPass' type='password' placeholder='" +
          (cfg.mqttPass.length() ? keep : String("")) + "'>";
  page += inputRow("Topic", "mTopic", cfg.mqttTopic);
  page += "</fieldset><button type='submit'>บันทึกและรีสตาร์ท</button></form>"
          "<p><small>แดชบอร์ด: https://iot.pcat.in.th/PM2.5</small></p></body></html>";
  server.send(200, "text/html; charset=utf-8", page);
}

void handleJson() {
  String j = "[";
  for (int i = 0; i < NSENS; i++) { if (i) j += ","; j += dataJson(i, false); }
  server.send(200, "application/json", j + "]");
}

void handleSave() {
  prefs.begin("pm25", false);
  prefs.putString("ssid", server.arg("ssid"));
  if (server.arg("pass").length()) prefs.putString("pass", server.arg("pass"));
  String id = server.arg("devId"); id.trim();
  prefs.putString("devId", id.length() ? id : ("PM" + macId()));
  String nm = server.arg("name"); nm.trim(); nm.replace("\"", "'"); nm.replace("\\", "/");
  prefs.putString("name", nm);
  prefs.putUShort("intv", constrain(server.arg("intv").toInt(), 10, 3600));
  String host = server.arg("mHost"); host.trim();
  prefs.putString("mHost", host);
  prefs.putUShort("mPort", constrain(server.arg("mPort").toInt(), 1, 65535));
  prefs.putString("mUser", server.arg("mUser"));
  if (server.arg("mPass").length()) prefs.putString("mPass", server.arg("mPass"));
  prefs.putString("mTopic", server.arg("mTopic"));
  prefs.end();
  server.send(200, "text/html; charset=utf-8", "<meta charset='utf-8'><h2>บันทึกแล้ว กำลังรีสตาร์ท...</h2>");
  delay(1500);
  ESP.restart();
}

void webBegin() {
  server.on("/", handleRoot);
  server.on("/data.json", handleJson);
  server.on("/save", HTTP_POST, handleSave);
  if (configMode) server.onNotFound(handleRoot);   // captive portal
  server.begin();
}

void startConfigPortal() {
  configMode = true;
  WiFi.disconnect();
  WiFi.mode(WIFI_AP_STA);
  apSsid = "PCAT-PM25-" + macId();
  WiFi.softAP(apSsid.c_str());
  dns.start(53, "*", WiFi.softAPIP());
  webBegin();
  Serial.printf("Config mode: AP '%s' -> http://%s\n", apSsid.c_str(), WiFi.softAPIP().toString().c_str());
}

bool buttonHeldAtBoot() {
  uint32_t t = millis();
  while (millis() - t < 1000) {
    if (digitalRead(BUTTON_PIN) == HIGH) return false;
    delay(10);
  }
  return true;
}

void pmsAllLoop() { for (int i = 0; i < NSENS; i++) pmsLoop(i); }

void setup() {
  pinMode(WDT_DONE_PIN, OUTPUT);
  digitalWrite(WDT_DONE_PIN, HIGH);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  delay(300);
  Serial.println("\nPCAT PM2.5 FW " FW_VERSION);
  loadConfig();
  for (int i = 0; i < NSENS; i++) pmsBegin(sens[i]);
  Serial.printf("Device %s name='%s' MQTT %s:%u topic %s every %us\n", cfg.devId.c_str(), cfg.name.c_str(),
                cfg.mqttHost.c_str(), cfg.mqttPort, cfg.mqttTopic.c_str(), cfg.interval);

  if (buttonHeldAtBoot() || cfg.ssid.isEmpty()) { startConfigPortal(); return; }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(("pcat-" + cfg.devId).c_str());
  WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
  uint32_t t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < WIFI_TIMEOUT_MS) {
    feedWatchdog(); pmsAllLoop(); delay(50);
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("ต่อ WiFi ไม่ได้ -> โหมดตั้งค่า");
    startConfigPortal();
    return;
  }
  WiFi.setAutoReconnect(true);
  Serial.printf("WiFi OK IP %s\n", WiFi.localIP().toString().c_str());
  webBegin();
}

void loop() {
  static uint32_t lastFeed = 0, lastBlink = 0, lastLog = 0;
  if (millis() - lastFeed > 20000) { feedWatchdog(); lastFeed = millis(); }
  pmsAllLoop();
  server.handleClient();
  if (millis() - lastLog > 5000) {
    lastLog = millis();
    Serial.printf("[%s] IN PM2.5=%u %s | OUT PM2.5=%u %s | wifi=%s mqtt=%s\n",
                  configMode ? ("SETUP AP " + apSsid).c_str() : cfg.devId.c_str(),
                  sens[0].v[4], pmsAlive(sens[0]) ? "ok" : "no", sens[1].v[4], pmsAlive(sens[1]) ? "ok" : "no",
                  WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "-", mqtt.connected() ? "ok" : "-");
  }
  if (configMode) {
    dns.processNextRequest();
    if (millis() - lastBlink > 150) { lastBlink = millis(); digitalWrite(LED_PIN, !digitalRead(LED_PIN)); }
    if (millis() > 600000UL && !cfg.ssid.isEmpty() && WiFi.softAPgetStationNum() == 0) ESP.restart();
    return;
  }
  mqttLoop();
  publishLoop();
  if (AUTO_RESTART_MS && millis() > AUTO_RESTART_MS) ESP.restart();
}
