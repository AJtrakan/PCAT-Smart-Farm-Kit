// [CAMBOX] กล่องกล้อง AI (เครื่องลูก + PlantCam ทาง UART) | ESP32-S3 Smart-PCAT V.3.1.0 - WiFi + LoRa 2.4GHz (E28-2G4M20SX / SX1280) + MQTT
// - LED GPIO13: กระพริบถี่ (100ms) เมื่อเชื่อมต่อ WiFi ไม่ได้ / กระพริบ 3 ครั้งแล้วดับเมื่อเชื่อมต่อได้
// - ปุ่ม GPIO6 (ต่อลง GND): กดค้างตั้งแต่ตอนบูต (~1 วินาที) -> เข้าโหมด AP ตั้งค่า
//   AP: "Smart-PCAT-<รหัสเครื่อง>" (ไม่มีรหัส) -> เปิด http://192.168.4.1
//   ในโหมดตั้งค่า LED จะกระพริบ 5 ครั้ง แล้วกระพริบช้า (500ms)
// - หน้าตั้งค่า: ชื่อ/รหัสเครื่อง, WiFi, Server/MQTT, LoRa (CH, SF, BW, Power, Address)
// - LoRa: ส่ง hello ครั้งเดียวหลังบูต + ตอบ PING, รับแพ็กเก็ตแล้วแสดงที่ Serial และส่งต่อขึ้น MQTT
//   รูปแบบแพ็กเก็ต: "<addr>|<devId>|<ข้อความ>"
// - MQTT topic: <topic>/<devId>/status (ทุก 30 วินาที), <topic>/<devId>/lora (เมื่อรับ LoRa)
// ไลบรารี: RadioLib, PubSubClient

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <SPI.h>
#include <RadioLib.h>
#include <PubSubClient.h>
#include <Update.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <DHT.h>
#include <mbedtls/base64.h>

#define FW_VERSION "1.2.0"

#ifndef LORA_MASTER
#define LORA_MASTER 0   // โปรแกรมนี้เป็น SLAVE
#endif
#ifndef CAM_BOX
#define CAM_BOX 1   // 1 = กล่องกล้อง AI (smart_pcat_cambox): ขา RS485 ต่อกล้อง PlantCam แทนเซนเซอร์ดิน
#endif

#define LED_PIN    13
#define BUTTON_PIN 6
#define DHT_PIN    (LORA_MASTER ? 47 : 39)   // AM2302 (DHT22): Master ต่อที่ IO47, Slave ต่อที่ IO39
#define VALVE_OPEN_PIN  47   // วาล์วน้ำไฟฟ้า (Slave): เปิด = 47 HIGH / 21 LOW
#define VALVE_CLOSE_PIN 21   //                    ปิด  = 47 LOW  / 21 HIGH, หยุด = LOW ทั้งคู่
#define VALVE_MOVE_MS   5000
#define RELAY2_PIN      2    // RELAY2: ทำงาน (HIGH) เมื่อสั่งเปิดวาล์ว, หยุด (LOW) เมื่อสั่งปิด
#define POWER_SAVE (!LORA_MASTER)  // Slave (แบต/โซลาร์): ประหยัดพลังงานตลอด = ปิด WiFi ใช้ LoRa อย่างเดียว, CPU 80 MHz
#define PS_WIFI_MS 600000UL        // สั่งเปิด WiFi (เช่น เพื่ออัปเดตเฟิร์มแวร์) ได้ครั้งละ 10 นาที แล้วปิดเอง
#define WIFI_TIMEOUT_MS 30000 // Slave: ต่อ WiFi ไม่ได้เกิน 30 วินาที -> ปิด WiFi ใช้ LoRa อย่างเดียว
#define RELAY1_PIN      1    // RELAY1: ทำงาน (HIGH) เมื่อโหมดอัตโนมัติเปิด
#define IN1_PIN 11   // สวิตช์ IN1 (กด = LOW): กดสลับโหมดอัตโนมัติ เปิด/ปิด
#define IN2_PIN 38   // สวิตช์ IN2 (กด = LOW)
#define DATA_SEND_MS 60000 // ส่งข้อมูลอุณหภูมิ/ความชื้น ทุก 1 นาที (MQTT status + Master ถาม Slave ทาง LoRa)
#define DHT_READ_MS 5000  // อ่าน AM2302 ทุก 5 วินาที
#define DHT_RETRY_MS 2500 // อ่านพลาด: ลองใหม่เร็วขึ้น (เซนเซอร์ต้องเว้นอย่างน้อย 2 วินาที)
#define DHT_HOLD_MS 300000UL  // อ่านพลาด: คงค่าล่าสุดไว้ 5 นาที ก่อนแสดงเป็นค่าว่าง
#define DHT_REINIT_FAILS 12   // พลาดติดกัน 12 ครั้ง (~30 วินาที): รีเซ็ตขา DATA แล้วเริ่มเซนเซอร์ใหม่
#define RS485_TX   48   // RS485 (Modbus RTU, ทิศทางอัตโนมัติ) — ทดสอบจริงแล้ว: TX=48 RX=45
#define RS485_RX   45
#define SOIL_ADDR  1    // เซนเซอร์ 1: ดิน 7-in-1 (ความชื้น อุณหภูมิ EC pH N P K) UID 1
#define TH_ADDR    2    // เซนเซอร์ 2: ความชื้น/อุณหภูมิ 2 ค่า UID 2 (ต้องตั้ง UID ไม่ซ้ำกัน)
#define SOIL_READ_MS 10000  // อ่านเซนเซอร์ RS485 ทุก 10 วินาที
#define WDT_DONE_PIN 12   // TPL5010 DONE (R1=30k -> timeout ~1 นาที)
#define WDT_ENABLE 1      // ส่งพัลส์ DONE ให้ TPL5010 ทุก WDT_FEED_MS
#define WDT_START_MS 5000 // เริ่มส่งพัลส์หลังบูตเสร็จ (ไม่ยุ่งกับ GPIO12 ช่วงเปิดไฟ)
#define WDT_FEED_MS 30000 // ส่งพัลส์ทุก 30 วินาที (ครึ่งหนึ่งของ timeout ~1 นาทีของ TPL5010 เผื่อคลาดเคลื่อน)
#define AUTO_RESTART_MS (LORA_MASTER ? 86400000UL : 0UL)  // Master: รีเซ็ตตัวเองทุก 24 ชั่วโมง (0 = ไม่รีเซ็ต) กันเครื่องค้าง
#define MASTER_LOST_MS 300000UL  // Slave: ไม่ได้ยิน Master ทาง LoRa เกิน 5 นาที -> เปิดโหมด WiFi ส่งข้อมูล/รับคำสั่งเอง
#define WIFI_RETRY_MS  300000UL  // Slave โหมด WiFi: ต่อ WiFi ไม่ได้ -> ลองใหม่ทุก 5 นาที

unsigned long wdtManualCount = 0;

// GPIO12 ตั้งเป็น OUTPUT HIGH ตั้งแต่ต้น setup() — พัลส์ = LOW 10us แล้วกลับ HIGH (ขอบขาขึ้น)
void pulseDone() {
  digitalWrite(WDT_DONE_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(WDT_DONE_PIN, HIGH);
}

// ส่งพัลส์ DONE ให้ TPL5010 ไม่ให้รีเซ็ตบอร์ด
void feedWatchdog() {
#if !WDT_ENABLE
  return;
#endif
  if (millis() < WDT_START_MS) return;
  pulseDone();
}

// ---------- E28-2G4M20SX (SX1280) ----------
#define LORA_SCK    18
#define LORA_MISO   17
#define LORA_MOSI   16
#define LORA_NSS    8
#define LORA_RST    3
#define LORA_BUSY   7
#define LORA_DIO1   15
#define LORA_TXEN   5
#define LORA_RXEN   4

SX1280 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
bool loraOk = false;
volatile bool loraFlag = false;
uint32_t loraTxCount = 0;
uint32_t txOkCount = 0, txFailCount = 0;
int lastTxCode = 0;

ICACHE_RAM_ATTR void onLoraIrq() { loraFlag = true; }

String apSsid;

Preferences prefs;
WebServer server(80);
DNSServer dns;
WiFiClient netClient;
PubSubClient mqtt(netClient);
bool configMode = false;
unsigned long lastBlink = 0;
bool ledState = false;

// ---------- ค่าตั้งค่าทั้งหมด (เก็บใน NVS) ----------
struct Config {
  String ssid, pass;
  String devId;                       // ชื่อ/รหัสเครื่อง
  String mqttHost, mqttUser, mqttPass, mqttTopic;
  uint16_t mqttPort;
  uint8_t loraCh;                     // CH 0-40 -> 2402 + 2*CH MHz
  uint8_t loraAddr;                   // LoRa ID 0-16 (0 = Master)
  String masterDev;                   // Slave: รหัส Master ที่ได้ยินล่าสุดทาง LoRa (ใช้รับคำสั่งในโหมด WiFi)
} cfg;

// Slave โหมด WiFi สำรอง: เมื่อติดต่อ Master ทาง LoRa ไม่ได้
bool wifiFallback = false;
unsigned long lastMasterMs = 0, fallbackTryMs = 0;

// ค่า LoRa คงที่ (ทุกเครื่องต้องเหมือนกัน)
#define LORA_SF   7
#define LORA_BW   812.5
#define LORA_PWR  13
#define LORA_MAX_ID 16   // ID สูงสุด 16 เครื่อง

String macId() {
  uint64_t mac = ESP.getEfuseMac();
  char id[7];
  sprintf(id, "%06X", (uint32_t)(mac >> 24) & 0xFFFFFF);  // 3 ไบต์ท้ายของ MAC
  return String(id);
}

float loraFreqMHz() { return 2402.0 + 2.0 * cfg.loraCh; }

void loadConfig() {
  prefs.begin("wifi", true);
  cfg.ssid      = prefs.getString("ssid", "");
  cfg.pass      = prefs.getString("pass", "");
  cfg.devId     = prefs.getString("devId", "");
  cfg.mqttHost  = prefs.getString("mHost", "");
  cfg.mqttPort  = prefs.getUShort("mPort", 1883);
  cfg.mqttUser  = prefs.getString("mUser", "");
  cfg.mqttPass  = prefs.getString("mPass", "");
  cfg.mqttTopic = prefs.getString("mTopic", "PCAT_Kit");
  if (cfg.mqttTopic == "smart-pcat" || cfg.mqttTopic.isEmpty()) cfg.mqttTopic = "PCAT_Kit";   // ย้าย topic เดิมไป PCAT_Kit
  cfg.loraCh    = prefs.getUChar("lCh", 0);
  cfg.loraAddr  = prefs.getUChar("lAddr", 1);
  if (cfg.loraAddr > LORA_MAX_ID) cfg.loraAddr = LORA_MAX_ID;
  cfg.masterDev = prefs.getString("mDev", "");
  prefs.end();
  // ชื่อเครื่องว่าง หรือยังเป็น "Master" -> ใช้รหัส MAC เพื่อให้เว็บค้นหาเครื่องด้วยรหัสได้
  if (cfg.devId.isEmpty() || cfg.devId.equalsIgnoreCase("Master")) cfg.devId = macId();
}

void printConfig() {
  Serial.printf("Device ID : %s (MAC ID %s)\n", cfg.devId.c_str(), macId().c_str());
  Serial.printf("WiFi SSID : %s\n", cfg.ssid.c_str());
  Serial.printf("MQTT      : %s:%u user=%s topic=%s\n", cfg.mqttHost.c_str(), cfg.mqttPort,
                cfg.mqttUser.c_str(), cfg.mqttTopic.c_str());
  Serial.printf("LoRa      : %s ID=%u CH%u (%.0f MHz)\n", LORA_MASTER ? "MASTER" : "SLAVE",
                cfg.loraAddr, cfg.loraCh, loraFreqMHz());
}

// ---------- LoRa ----------
void loraBegin() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  radio.setRfSwitchPins(LORA_RXEN, LORA_TXEN);
  int st = radio.begin(loraFreqMHz(), LORA_BW, LORA_SF, 7, RADIOLIB_SX128X_SYNC_WORD_PRIVATE,
                       LORA_PWR, 12);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa init FAILED, code %d\n", st);
    loraOk = false;
    return;
  }
  radio.setDio1Action(onLoraIrq);
  st = radio.startReceive();
  if (st != RADIOLIB_ERR_NONE) Serial.printf("LoRa startReceive after init FAILED, code %d\n", st);
  loraOk = true;
  Serial.println("LoRa init OK");
}

// กลับเข้าโหมดรับ ถ้าโมดูลปฏิเสธคำสั่ง -> รีเซ็ตโมดูลแล้วเข้าโหมดรับใหม่
void loraStartRx() {
  loraFlag = false;
  int st = radio.startReceive();
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa startReceive FAILED (code %d) -> reinit\n", st);
    radio.clearDio1Action();
    loraBegin();
  }
}

void mqttPublish(const String& sub, const String& payload) {
  if (!mqtt.connected()) return;
  String t = cfg.mqttTopic + "/" + cfg.devId + "/" + sub;
  mqtt.publish(t.c_str(), payload.c_str());
}

// โหมดของเครื่อง -> <topic>/<รหัสเครื่อง>/mode = "auto" | "manual" (retained: เว็บเปิดมาเห็นค่าล่าสุดทันที)
void publishMode(const String& dev, int a) {
  if (a < 0 || !mqtt.connected()) return;
  String t = cfg.mqttTopic + "/" + dev + "/mode";
  mqtt.publish(t.c_str(), a ? "auto" : "manual", true);
}

// ส่งโดยอ่านสถานะ TX_DONE จากชิปผ่าน SPI (ไม่พึ่งขา DIO1)
int loraTxPolled(const String& pkt) {
  radio.standby();
  delay(2);
  String tmp = pkt;
  int st = radio.startTransmit(tmp);
  if (st != RADIOLIB_ERR_NONE) return st;
  uint32_t t0 = millis();
  while (!(radio.getIrqStatus() & RADIOLIB_SX128X_IRQ_TX_DONE)) {
    if (millis() - t0 > 500) { radio.finishTransmit(); return RADIOLIB_ERR_TX_TIMEOUT; }
    delay(1);
  }
  radio.finishTransmit();
  return RADIOLIB_ERR_NONE;
}

void loraSend(const String& msg) {
  if (!loraOk) return;
  String pkt = String(cfg.loraAddr) + "|" + cfg.devId + "|" + msg;
  bool ledWas = digitalRead(LED_PIN);
  digitalWrite(LED_PIN, HIGH);          // LED ติดระหว่างส่ง LoRa
  uint32_t ledOn = millis();
  int st = loraTxPolled(pkt);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa TX retry after reinit (code %d)\n", st);
    loraBegin();
    if (!loraOk) return;
    st = loraTxPolled(pkt);
  }
  lastTxCode = st;
  if (st == RADIOLIB_ERR_NONE) txOkCount++; else txFailCount++;
  if (st == RADIOLIB_ERR_NONE) Serial.printf("LoRa TX OK : %s\n", pkt.c_str());
  else Serial.printf("LoRa TX FAIL (code %d) : %s\n", st, pkt.c_str());
  while (millis() - ledOn < 80) delay(1);   // ให้เห็นกระพริบอย่างน้อย 80ms
  digitalWrite(LED_PIN, ledWas);
  loraStartRx();
}

// ---------- บันทึกการรับ LoRa + ตารางสแกน ----------
#define RX_LOG_SIZE 20
struct RxLog { uint32_t t; String data; float rssi, snr; };
RxLog rxLog[RX_LOG_SIZE];
int rxLogCount = 0, rxLogHead = 0;
uint32_t rxTotal = 0;

#define MAX_NODES 32
int8_t wifiReq = 0;   // Slave: 1 = ขอเปิด WiFi, -1 = ขอปิด WiFi (จากคำสั่ง LoRa/MQTT)
struct Node { uint8_t id; String devId; float rssiMaster, snrMaster, rssiNode, temp, hum; uint32_t t; int8_t in1, in2, valve; float soil[9]; int8_t autoM; };
Node nodes[MAX_NODES];
int nodeCount = 0;
uint32_t scanStartMs = 0;
#define REPLY_BASE_MS 200                     // รอ Master สลับเป็นโหมดรับ
#define REPLY_SLOT_MS 80                      // Slave ID n ตอบหลัง PING 200 + n*80ms
#define SCAN_WINDOW_MS (REPLY_BASE_MS + (LORA_MAX_ID + 1) * REPLY_SLOT_MS + 1500)

// ---------- AM2302 ----------
DHT dht(DHT_PIN, DHT22);
float curTemp = NAN, curHum = NAN;
uint32_t dhtFail = 0, dhtFailTotal = 0, dhtReinits = 0, dhtOkMs = 0;

// เซนเซอร์ค้าง: ดึงขา DATA ลง LOW ชั่วครู่ แล้วเริ่มใหม่ (ถ้ายังค้างอยู่ ต้องถอดไฟเลี้ยงเซนเซอร์)
void dhtReinit() {
  pinMode(DHT_PIN, OUTPUT);
  digitalWrite(DHT_PIN, LOW);
  delay(20);
  pinMode(DHT_PIN, INPUT_PULLUP);
  dht.begin();
  dhtReinits++;
  Serial.printf("AM2302: re-init #%lu\n", dhtReinits);
}

void sensorLoop() {
  static uint32_t last = 0;
  if (last && millis() - last < (dhtFail ? DHT_RETRY_MS : DHT_READ_MS)) return;
  last = millis();
  float h = NAN, t = NAN;
  if (dht.read(true)) { h = dht.readHumidity(); t = dht.readTemperature(); }
  if (isnan(h) || isnan(t)) {
    dhtFail++; dhtFailTotal++;
    if (!dhtOkMs || millis() - dhtOkMs > DHT_HOLD_MS) { curTemp = NAN; curHum = NAN; }   // คงค่าเดิมไว้ 5 นาที
    if (dhtFail % DHT_REINIT_FAILS == 0) dhtReinit();
    Serial.printf("AM2302: read fail (%lu in a row)\n", dhtFail);
    return;
  }
  dhtFail = 0;
  dhtOkMs = millis();
  curTemp = t; curHum = h;
}

// ---------- วาล์วน้ำไฟฟ้า (เฉพาะ Slave) ----------
enum ValveState { V_UNKNOWN, V_OPEN, V_CLOSED, V_OPENING, V_CLOSING };
ValveState valveState = V_UNKNOWN;
uint32_t valveStartMs = 0;

const char* valveName(int v) {
  switch (v) {
    case V_OPEN: return "open";
    case V_CLOSED: return "closed";
    case V_OPENING: return "opening";
    case V_CLOSING: return "closing";
    default: return "unknown";
  }
}

void valveStop() {
  digitalWrite(VALVE_OPEN_PIN, LOW);
  digitalWrite(VALVE_CLOSE_PIN, LOW);
}

void valveCmd(bool open) {
  if (LORA_MASTER) return;
  valveStop();
  delay(100);   // กันไม่ให้ทั้งสองขา HIGH พร้อมกันตอนกลับทิศ
  digitalWrite(open ? VALVE_OPEN_PIN : VALVE_CLOSE_PIN, HIGH);
  valveState = open ? V_OPENING : V_CLOSING;
  digitalWrite(RELAY2_PIN, open ? HIGH : LOW);   // relay2 ทำงานตามวาล์ว
  valveStartMs = millis();
  Serial.printf("Valve: %s\n", open ? "opening" : "closing");
}

void valveLoop() {
  if ((valveState == V_OPENING || valveState == V_CLOSING) && millis() - valveStartMs >= VALVE_MOVE_MS) {
    valveStop();
    valveState = (valveState == V_OPENING) ? V_OPEN : V_CLOSED;
    Serial.printf("Valve: %s\n", valveName(valveState));
    if (!LORA_MASTER && loraOk) loraSend(String("VALVE ") + valveName(valveState));   // แจ้ง Master เมื่อเปิด/ปิดเสร็จ
    publishSelfData();   // WiFi: แจ้งเซิร์ฟเวอร์ตรง
  }
}

int valveFromName(const String& n) {
  for (int v = 0; v <= 4; v++) if (n == valveName(v)) return v;
  return -1;
}

// ---------- สวิตช์ IN1/IN2 (กด = LOW, ค่า 1 = กด/ทำงาน) ----------
int8_t in1 = -1, in2 = -1;
bool autoMode = false;   // โหมดอัตโนมัติ (จำค่าไว้ใน NVS แม้ไฟดับ)

void autoApply() { digitalWrite(RELAY1_PIN, autoMode ? HIGH : LOW); }

void setAutoMode(bool on) {
  autoMode = on;
  autoApply();
  prefs.begin("wifi", false);
  prefs.putBool("auto", on);
  prefs.end();
  publishMode(cfg.devId, on ? 1 : 0);
  Serial.println(String("Auto mode: ") + (on ? "ON" : "OFF") + " (RELAY1 " + (on ? "ON)" : "OFF)"));
}


void inputsSetup() {
  if (LORA_MASTER) return;   // Master ไม่มีสวิตช์ IN1/IN2 และ RELAY1 (มีแค่ AM2302 ที่ IO47)
  prefs.begin("wifi", true);
  autoMode = prefs.getBool("auto", false);
  prefs.end();
  pinMode(RELAY1_PIN, OUTPUT);
  autoApply();
  pinMode(IN1_PIN, INPUT_PULLUP);
  pinMode(IN2_PIN, INPUT_PULLUP);
  in1 = digitalRead(IN1_PIN) == LOW;
  in2 = digitalRead(IN2_PIN) == LOW;
}

void inputLoop() {
  if (LORA_MASTER) return;   // Master ไม่มีสวิตช์
  static uint32_t lastPoll = 0, changeMs = 0;
  static int8_t pend1 = -1, pend2 = -1;
  if (millis() - lastPoll < 10) return;
  lastPoll = millis();
  int8_t r1 = digitalRead(IN1_PIN) == LOW, r2 = digitalRead(IN2_PIN) == LOW;
  if (r1 == in1 && r2 == in2) { pend1 = -1; return; }
  if (r1 != pend1 || r2 != pend2) { pend1 = r1; pend2 = r2; changeMs = millis(); return; }
  if (millis() - changeMs < 50) return;   // debounce 50ms
  bool in1Pressed = (r1 == 1 && in1 == 0);
  bool in2Pressed = (r2 == 1 && in2 == 0);
  in1 = r1; in2 = r2; pend1 = -1;
  // กด IN1 = สลับโหมดอัตโนมัติ (+ relay1 IO1)
  if (in1Pressed) setAutoMode(!autoMode);
  // Slave: กด IN2 = สลับเปิด/ปิดวาล์ว (+ relay2) — ไม่รับระหว่างวาล์วกำลังเคลื่อน
  if (!LORA_MASTER && in2Pressed && valveState != V_OPENING && valveState != V_CLOSING)
    valveCmd(valveState != V_OPEN);
  Serial.println("Input: IN1=" + String(in1) + " IN2=" + String(in2));
  mqttPublish("input", "{\"in1\":" + String(in1) + ",\"in2\":" + String(in2) + ",\"auto\":" + String(autoMode ? 1 : 0) + "}");
  if (!LORA_MASTER && loraOk) loraSend("IN " + String(in1) + " " + String(in2) + " " + String(autoMode ? 1 : 0));   // แจ้ง Master ทันทีเมื่อเปลี่ยน
}

// ---------- เซนเซอร์ดิน RS485 Modbus RTU ----------
// ชนิด 7-in-1: reg0 ความชื้น x0.1 %, reg1 อุณหภูมิ x0.1 C, reg2 EC uS/cm, reg3 pH x0.1, reg4-6 N P K mg/kg
HardwareSerial RS485(1);
float soilVal[9] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN};   // 0-6 เซนเซอร์ 1, 7-8 เซนเซอร์ 2
uint32_t soilBaud = 0;     // baud ที่ตอบได้ (0 = ยังไม่พบเซนเซอร์)
bool s1Ok = false, s2Ok = false;
uint8_t s1Fail = 0, s2Fail = 0;
// สอบเทียบ pH: pH = phA * ค่าดิบ + phB (ค่าโรงงานตามคู่มือ = ค่าดิบ / 100) จำไว้ใน NVS
float phA = 0.01f, phB = 0.0f;
int32_t phRaw = -1;            // ค่าดิบ pH ล่าสุดจากเซนเซอร์ (reg 0003H)
float npkK[3] = {1, 1, 1};    // ตัวคูณ N, P, K (ปรับให้ตรงกับเครื่องวัดอ้างอิง) จำไว้ใน NVS
uint16_t npkRaw[3] = {0, 0, 0};
uint32_t phPollMs = 0;

// ---------- กล้อง AI (PlantCam) ต่อ UART ที่ขา RS485 (ถอดบอร์ด RS485 ออก) ----------
// สาย: กล้อง TX IO21 -> กล่อง IO45 (RS485_RX), กล้อง RX IO20 <- กล่อง IO48 (RS485_TX), GND ร่วมกัน
// ใช้เฉพาะเฟิร์มแวร์กล่องกล้อง (CAM_BOX 1): ไม่อ่านเซนเซอร์ดิน ฟังกล้องที่ 9600 bps ตลอด
#define CAM_BAUD 115200
const bool camMode = CAM_BOX && !LORA_MASTER;
// รูปจากกล้อง: UART เป็นบล็อก 512 ไบต์ -> LoRa เป็นชิ้น 168 ไบต์ (base64) ทีละชิ้น รอ IMGK จาก Master
#define IMG_MAX   40000
#define IMG_CHUNK 168
#define IMG_BLOCK 512
uint8_t* imgBuf = nullptr;
uint32_t imgLen = 0, imgGot = 0;
bool imgReady = false;                 // รับจากกล้องครบแล้ว รอส่ง LoRa
String imgDev;
uint16_t imgSeq = 0, imgChunks = 0;    // ชิ้นที่ 0 = หัว IMGS, 1..imgChunks = ข้อมูล
uint32_t imgSentMs = 0, imgStartMs = 0;
uint8_t imgTries = 0;
int32_t rxBlockIdx = -1;               // กำลังรับบล็อกดิบจากกล้อง
uint16_t rxBlockN = 0, rxBlockFill = 0;
uint8_t rxBlockX = 0;
uint32_t rxBlockMs = 0;
uint8_t rxBlock[IMG_BLOCK];
// Master: ประกอบรูปจากชิ้น LoRa
uint8_t* mImg = nullptr;
uint32_t mImgLen = 0, mImgGot = 0;
uint16_t mImgNext = 0;
uint8_t mImgFrom = 0;
String mImgDev;
String imgDbg, camDbg;
// คำสั่งจากเว็บถึงกล้องทาง LoRa (กล้องต่อ WiFi ไม่ได้)
// กล่อง: เก็บคำสั่งไว้ ให้กล้องตอนกล้องทัก (CAMOK <คำสั่ง>) แล้วแจ้ง Master ว่าส่งแล้ว (CAMDONE)
String camCmd, camCmdDone, boxMsg;
uint32_t camCmdDoneMs = 0, boxMsgMs = 0, camHiMs = 0;
uint8_t boxMsgTries = 0;
// Master: กล้องที่อยู่หลังกล่องแต่ละตัว (จำใน NVS "camL" = "dev:id;dev:id")
struct CamLink { String dev, cmd, boxCmd; uint8_t id; uint32_t ms; uint8_t tries; bool sub; };
CamLink camLinks[4];
int camLinkN = 0;                         // สถานะรูปล่าสุด (แสดงใน /lora.json)
String camDev, camPending, camLast;     // camPending = ผลที่ยังไม่ได้รับ CAMOK จาก Master
uint32_t camSeenMs = 0, camSentMs = 0, camOkMs = 0;
uint8_t camTries = 0;         // เวลาที่หน้าสอบเทียบถามค่าล่าสุด (ระหว่างสอบเทียบอ่านเซนเซอร์ถี่ขึ้น)

uint16_t mbCrc(const uint8_t* b, int n) {
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; i++) {
    c ^= b[i];
    for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
  }
  return c;
}

// ส่งเฟรม Modbus แล้วรอคำตอบยาว need ไบต์ (ตรวจ CRC)
bool mbXfer(uint8_t* q, int qlen, uint8_t* r, int need) {
  uint16_t c = mbCrc(q, qlen - 2); q[qlen - 2] = c & 0xFF; q[qlen - 1] = c >> 8;
  while (RS485.available()) RS485.read();
  RS485.write(q, qlen);
  RS485.flush();
  int got = 0;
  uint32_t t0 = millis();
  while (got < need && millis() - t0 < 400) {
    if (RS485.available()) r[got++] = RS485.read();
    else delay(1);
  }
  if (got < need || r[0] != q[0]) return false;
  return (r[need - 2] | (r[need - 1] << 8)) == mbCrc(r, need - 2);
}

// อ่าน holding register (func 0x03)
bool mbRead(uint8_t addr, uint16_t start, uint8_t cnt, uint16_t* out) {
  uint8_t q[8] = {addr, 0x03, (uint8_t)(start >> 8), (uint8_t)start, 0, cnt, 0, 0};
  uint8_t r[64];
  if (!mbXfer(q, 8, r, 5 + cnt * 2) || r[1] != 0x03 || r[2] != cnt * 2) return false;
  for (int i = 0; i < cnt; i++) out[i] = (r[3 + i * 2] << 8) | r[4 + i * 2];
  return true;
}

// เขียน register เดียว (func 0x06) เช่นเปลี่ยน UID ที่ 0x07D0
bool mbWrite(uint8_t addr, uint16_t reg, uint16_t val) {
  uint8_t q[8] = {addr, 0x06, (uint8_t)(reg >> 8), (uint8_t)reg, (uint8_t)(val >> 8), (uint8_t)val, 0, 0};
  uint8_t r[8];
  return mbXfer(q, 8, r, 8) && r[1] == 0x06;
}

// อ่านทีละ register (จาก Board5_TX: เซนเซอร์ดินตัวนี้ขอหลายตัวพร้อมกันแล้วค่าหลังเป็น 0)
bool mbReadEach(uint8_t addr, uint8_t cnt, uint16_t* out) {
  for (uint8_t i = 0; i < cnt; i++) {
    if (!mbRead(addr, i, 1, out + i)) return false;
    delay(50);
  }
  return true;
}

void soilSetup() {
  if (LORA_MASTER) return;
  prefs.begin("wifi", true);
  phA = prefs.getFloat("phA", 0.01f);
  phB = prefs.getFloat("phB", 0.0f);
  npkK[0] = prefs.getFloat("kN", 1); npkK[1] = prefs.getFloat("kP", 1); npkK[2] = prefs.getFloat("kK", 1);
  prefs.end();
  if (camMode) RS485.setRxBufferSize(4096);   // บล็อกรูป 512 ไบต์จากกล้อง
  RS485.begin(camMode ? CAM_BAUD : 9600, SERIAL_8N1, RS485_RX, RS485_TX); }

void soilLoop() {
  if (LORA_MASTER) return;   // Master ไม่มีเซนเซอร์ดิน RS485
  if (camMode) return;       // ขา RS485 ใช้กับกล้อง AI
  static uint32_t last = 0;
  uint32_t iv = (phPollMs && millis() - phPollMs < 30000) ? 2000 : SOIL_READ_MS;   // กำลังสอบเทียบ pH: อ่านทุก 2 วินาที
  if (last && millis() - last < iv) return;
  last = millis();
  uint16_t r[7];
  if (!soilBaud) {   // ยังไม่พบ: ลองหา baud (2400/4800/9600 ตามคู่มือ)
    const uint32_t bauds[] = {9600, 4800, 2400};
    for (uint32_t b : bauds) {
      RS485.updateBaudRate(b); delay(20);
      if (mbRead(SOIL_ADDR, 0, 1, r) || mbRead(TH_ADDR, 0, 1, r)) { soilBaud = b; break; }
      feedWatchdog();
    }
    if (!soilBaud) return;
    Serial.printf("RS485 sensor found at %lu baud\n", soilBaud);
  }
  // เซนเซอร์ 1: 7-in-1 (ความชื้น/10, อุณหภูมิ/10 signed, EC, pH/100, N, P, K)
  if (mbReadEach(SOIL_ADDR, 7, r)) {
    s1Ok = true; s1Fail = 0;
    soilVal[0] = (int16_t)r[0] / 10.0; soilVal[1] = (int16_t)r[1] / 10.0; soilVal[2] = r[2];
    phRaw = r[3];
    soilVal[3] = phA * r[3] + phB; for (int i = 0; i < 3; i++) { npkRaw[i] = r[4 + i]; soilVal[4 + i] = round(npkK[i] * r[4 + i]); }
  } else if (++s1Fail >= 3) {
    s1Ok = false;
    for (int i = 0; i < 7; i++) soilVal[i] = NAN;
  }
  // เซนเซอร์ 2: ความชื้น/10, อุณหภูมิ/10 (signed)
  if (mbReadEach(TH_ADDR, 2, r)) {
    s2Ok = true; s2Fail = 0;
    soilVal[7] = (int16_t)r[0] / 10.0; soilVal[8] = (int16_t)r[1] / 10.0;
  } else if (++s2Fail >= 3) {
    s2Ok = false;
    soilVal[7] = soilVal[8] = NAN;
  }
}

// GET /rs485/probe : ส่งคำสั่งอ่านไป UID 1,2 ทุก baud แล้วแสดงไบต์ดิบที่ได้รับ (ไว้ตรวจสาย)
void handleProbe() {
  if (LORA_MASTER) { server.send(404, "text/plain", "Master has no RS485 sensor"); return; }
  String o;
  const uint32_t bauds[] = {2400, 4800, 9600};
  for (int sw = 0; sw < 2; sw++) {   // ลองทั้งขาที่ตั้งไว้ และแบบสลับ
  if (sw) RS485.setPins(RS485_TX, RS485_RX); else RS485.setPins(RS485_RX, RS485_TX);
  o += sw ? String("--- swapped pins ---") + char(10) : "--- TX" + String(RS485_TX) + " RX" + String(RS485_RX) + " ---" + char(10);
  for (uint32_t b : bauds) {
    RS485.updateBaudRate(b); delay(20);
    for (uint8_t a = 1; a <= 2; a++) {
      uint8_t q[8] = {a, 0x03, 0, 0, 0, 1, 0, 0};
      uint16_t c = mbCrc(q, 6); q[6] = c & 0xFF; q[7] = c >> 8;
      while (RS485.available()) RS485.read();
      RS485.write(q, 8); RS485.flush();
      uint32_t t0 = millis(); String hx; int n = 0;
      while (millis() - t0 < 300) { if (RS485.available()) { char h[4]; sprintf(h, "%02X ", RS485.read()); hx += h; n++; } else delay(1); }
      o += String(b) + " bps UID " + a + ": " + (n ? hx : String("(no reply)")) + "\n";
      feedWatchdog();
    }
  }
  }
  RS485.setPins(RS485_RX, RS485_TX);
  if (soilBaud) RS485.updateBaudRate(soilBaud);
  server.send(200, "text/plain", o);
}

// GET /rs485/scan?baud=4800 : หา UID 1-255 ที่ตอบ (timeout สั้น)
void handleRsScan() {
  if (LORA_MASTER) { server.send(404, "text/plain", "Master has no RS485 sensor"); return; }
  uint32_t b = server.hasArg("baud") ? server.arg("baud").toInt() : 4800;
  uint8_t fn = server.hasArg("fn") ? server.arg("fn").toInt() : 3;   // 3 หรือ 4
  RS485.updateBaudRate(b); delay(20);
  String o = "scan " + String(b) + " bps fn " + String(fn) + ":";
  int found = 0;
  for (int a = 1; a <= 255; a++) {
    uint8_t q[8] = {(uint8_t)a, fn, 0, 0, 0, 1, 0, 0};
    uint16_t c = mbCrc(q, 6); q[6] = c & 0xFF; q[7] = c >> 8;
    while (RS485.available()) RS485.read();
    RS485.write(q, 8); RS485.flush();
    uint32_t t0 = millis(); int n = 0; String hx;
    while (millis() - t0 < 60) { if (RS485.available()) { char h[4]; sprintf(h, "%02X ", RS485.read()); hx += h; n++; } else delay(1); }
    if (n) { o += "\nUID " + String(a) + ": " + hx; found++; }
    if (a % 20 == 0) feedWatchdog();
  }
  if (!found) o += " no reply";
  if (soilBaud) RS485.updateBaudRate(soilBaud);
  server.send(200, "text/plain", o);
}

// POST /rs485/uid?from=1&to=2 : เปลี่ยน UID ของเซนเซอร์ (ต่อเซนเซอร์ตัวนั้นตัวเดียวตอนตั้ง)
void handleSetUid() {
  if (LORA_MASTER) { server.send(404, "text/plain", "Master has no RS485 sensor"); return; }
  int from = server.arg("from").toInt(), to = server.arg("to").toInt();
  if (from < 1 || from > 254 || to < 1 || to > 254) { server.send(400, "text/plain", "from/to 1-254"); return; }
  if (!soilBaud) {
    const uint32_t bauds[] = {4800, 9600, 2400};
    uint16_t r[1];
    for (uint32_t b : bauds) { RS485.updateBaudRate(b); delay(20); if (mbRead(from, 0, 1, r)) { soilBaud = b; break; } }
  }
  bool ok = mbWrite(from, 0x07D0, to);
  server.send(ok ? 200 : 500, "text/plain", ok ? "UID " + String(from) + " -> " + String(to) + " OK" : String("no reply from UID ") + from);
}

String soilJson(const float* v) {
  return "{\"moist\":" + fnum(v[0]) + ",\"temp\":" + fnum(v[1]) + ",\"ec\":" + fnum(v[2]) + ",\"ph\":" + fnum(v[3]) +
         ",\"n\":" + fnum(v[4]) + ",\"p\":" + fnum(v[5]) + ",\"k\":" + fnum(v[6]) + ",\"moist2\":" + fnum(v[7]) + ",\"temp2\":" + fnum(v[8]) + "}";
}

void addRxLog(const String& d, float rssi, float snr) {
  rxLog[rxLogHead] = {millis(), d, rssi, snr};
  rxLogHead = (rxLogHead + 1) % RX_LOG_SIZE;
  if (rxLogCount < RX_LOG_SIZE) rxLogCount++;
  rxTotal++;
}

void updateNode(uint8_t id, const String& devId, float rssiM, float snrM, float rssiN,
                float temp = NAN, float hum = NAN) {
  int i = 0;
  while (i < nodeCount && nodes[i].id != id) i++;
  if (i == nodeCount) {
    if (nodeCount >= MAX_NODES) return;
    nodeCount++;
    nodes[i].rssiNode = NAN; nodes[i].temp = NAN; nodes[i].hum = NAN;
    nodes[i].in1 = -1; nodes[i].in2 = -1; nodes[i].valve = -1; nodes[i].autoM = -1;
    for (float& v : nodes[i].soil) v = NAN;
  }
  int8_t keep1 = nodes[i].in1, keep2 = nodes[i].in2, keepV = nodes[i].valve, keepA = nodes[i].autoM;
  if (isnan(rssiN)) { rssiN = nodes[i].rssiNode; temp = nodes[i].temp; hum = nodes[i].hum; }   // heartbeat: keep last PONG values
  float keepS[9];
  memcpy(keepS, nodes[i].soil, sizeof(keepS));
  nodes[i] = {id, devId, rssiM, snrM, rssiN, temp, hum, millis(), keep1, keep2, keepV};
  memcpy(nodes[i].soil, keepS, sizeof(keepS));
  nodes[i].autoM = keepA;
}

void setNodeInputs(uint8_t id, float a, float b) {
  for (int i = 0; i < nodeCount; i++)
    if (nodes[i].id == id) {
      if (!isnan(a)) nodes[i].in1 = (int8_t)a;
      if (!isnan(b)) nodes[i].in2 = (int8_t)b;
    }
}

void setNodeAuto(uint8_t id, float a) {
  for (int i = 0; i < nodeCount; i++)
    if (nodes[i].id == id && !isnan(a)) nodes[i].autoM = (int8_t)a;
}

void setNodeValve(uint8_t id, int v) {
  for (int i = 0; i < nodeCount; i++)
    if (nodes[i].id == id && v >= 0) nodes[i].valve = v;
}

uint32_t mqttFwdOk = 0, mqttFwdFail = 0;
String mqttFwdLast;

// Master: ส่งข้อมูลล่าสุดของ Slave ไป MQTT topic <topic>/<รหัส Slave>/data
void publishNode(uint8_t id, const String& msg) {
  for (int i = 0; i < nodeCount; i++) {
    if (nodes[i].id != id) continue;
    const Node& n = nodes[i];
    int sp = msg.indexOf(' ');
    String type = sp > 0 ? msg.substring(0, sp) : msg;
    String j = "{\"id\":" + String(n.id) + ",\"dev\":\"" + jsonEscape(n.devId) + "\",\"type\":\"" + jsonEscape(type) +
               "\",\"rssi\":" + fnum(n.rssiMaster) + ",\"snr\":" + fnum(n.snrMaster) + ",\"rssiNode\":" + fnum(n.rssiNode) +
               ",\"temp\":" + fnum(n.temp) + ",\"hum\":" + fnum(n.hum) +
               ",\"in1\":" + String(n.in1) + ",\"in2\":" + String(n.in2) + ",\"auto\":" + String(n.autoM) + ",\"soil\":" + soilJson(n.soil) +
               ",\"valve\":\"" + (n.valve >= 0 ? valveName(n.valve) : "unknown") + "\"}";
    if (!mqtt.connected()) return;
    String t = cfg.mqttTopic + "/" + n.devId + "/data";
    bool ok = mqtt.publish(t.c_str(), j.c_str());
    if (ok) mqttFwdOk++; else mqttFwdFail++;
    mqttFwdLast = t;
    publishMode(n.devId, n.autoM);   // ส่งต่อโหมดของเครื่องลูก
    Serial.println("MQTT " + t + (ok ? " OK" : " FAIL"));
    return;
  }
}

// Slave (WiFi): ส่งข้อมูลตัวเองไป <topic>/<รหัสเครื่อง>/data รูปแบบเดียวกับที่ Master ส่งต่อ (มีสถานะวาล์ว)
void publishSelfData() {
  if (LORA_MASTER || !mqtt.connected()) return;
  String j = "{\"id\":" + String(cfg.loraAddr) + ",\"dev\":\"" + jsonEscape(cfg.devId) + "\",\"type\":\"WIFI\"" +
             ",\"rssi\":null,\"snr\":null,\"rssiNode\":null,\"temp\":" + fnum(curTemp) + ",\"hum\":" + fnum(curHum) +
             ",\"in1\":" + String(in1) + ",\"in2\":" + String(in2) + ",\"auto\":" + String(autoMode ? 1 : 0) +
             ",\"soil\":" + soilJson(soilVal) + ",\"valve\":\"" + valveName(valveState) + "\",\"fallback\":" + (wifiFallback ? "true" : "false") + "}";
  mqttPublish("data", j);
}

// Slave: ได้รับแพ็กเก็ตจาก Master -> จำรหัส Master และออกจากโหมด WiFi สำรอง
void masterHeard(const String& dev) {
  lastMasterMs = millis();
  if (dev.length() && dev != cfg.masterDev) {
    cfg.masterDev = dev;
    prefs.begin("wifi", false); prefs.putString("mDev", dev); prefs.end();
    Serial.println("Master ID: " + dev);
  }
  if (wifiFallback) {
    wifiFallback = false;   // WiFi จะปิดเองเมื่อครบช่วง 10 นาที (ประหยัดพลังงาน)
    Serial.println("Master back -> LoRa mode");
    if (mqtt.connected()) mqttPublish("event", "lora_mode");
  }
}

// แปลง "CAM dev fw ok cycle batch photos valid canopy change growth baseline state
//        found total x y conf ai_ms errors sd_mb sleep_min" (21 ค่า) เป็น JSON แบบเดียวกับที่กล้องส่งเอง
String camJson(const String& body, const String& via, String& dev) {
  String t[21];
  int n = 0, pos = 4;
  if (!body.startsWith("CAM ")) return "";
  while (pos <= (int)body.length()) {
    int sp = body.indexOf(' ', pos);
    if (n >= 21) return "";
    t[n++] = body.substring(pos, sp < 0 ? body.length() : sp);
    if (sp < 0) break;
    pos = sp + 1;
  }
  if (n != 21) return "";
  for (int i = 0; i < 21; i++) {
    if (!t[i].length()) return "";
    for (char c : t[i]) if (!isalnum((unsigned char)c) && c != '.' && c != '-' && c != '_') return "";
  }
  auto num = [&](int i) { return t[i] == "nan" ? String("null") : t[i]; };
  auto pos0 = [&](int i) { return t[i].toInt() < 0 ? String("null") : t[i]; };
  dev = t[0];
  return "{\"dev\":\"" + t[0] + "\",\"fw\":\"" + t[1] + "\",\"ok\":" + (t[2] == "1" ? "true" : "false") +
         ",\"cycle\":" + t[3] + ",\"batch\":" + t[4] + ",\"photos\":" + t[5] + ",\"valid_samples\":" + t[6] +
         ",\"canopy_percent\":" + num(7) + ",\"change_previous_percent\":" + num(8) +
         ",\"growth_baseline_percent\":" + num(9) + ",\"baseline_percent\":" + num(10) +
         ",\"ai_state\":\"" + t[11] + "\",\"ai_found\":" + t[12] + ",\"ai_total\":" + t[13] +
         ",\"ai_x\":" + pos0(14) + ",\"ai_y\":" + pos0(15) + ",\"ai_confidence\":" + num(16) +
         ",\"ai_elapsed_ms\":" + t[17] + ",\"errors\":" + t[18] + ",\"sd_free_mb\":" + pos0(19) +
         ",\"rssi\":null,\"sleep_min\":" + t[20] + ",\"via\":\"lora\",\"message\":\"Sent over LoRa via " + via + "\"}";
}

bool camPublish(const String& body, const String& via) {
  String dev, j = camJson(body, via, dev);
  if (!j.length() || !mqtt.connected()) { camDbg = "pub skip len=" + String(j.length()) + " conn=" + String(mqtt.connected()); return false; }
  bool ok = mqtt.publish((cfg.mqttTopic + "/" + dev + "/plantcam").c_str(), j.c_str());
  camDbg = "pub " + String(ok ? "ok" : "FAIL") + " len=" + String(j.length()) + " state=" + String(mqtt.state());
  Serial.println("CAM -> MQTT " + dev + (ok ? " OK" : " FAIL"));
  return ok;
}

String camCmdTopic(const String& dev) { return cfg.mqttTopic + "/" + dev + "/cmd"; }

void camLinksSave() {
  String v;
  for (int i = 0; i < camLinkN; i++) v += camLinks[i].dev + ":" + String(camLinks[i].id) + ";";
  prefs.begin("wifi", false); prefs.putString("camL", v); prefs.end();
}

void camLinksLoad() {
  if (!LORA_MASTER) return;
  prefs.begin("wifi", true);
  String v = prefs.getString("camL", "");
  prefs.end();
  int pos = 0;
  while (camLinkN < 4 && pos < (int)v.length()) {
    int c = v.indexOf(':', pos), e = v.indexOf(';', pos);
    if (c < 0 || e < 0) break;
    CamLink& k = camLinks[camLinkN++];
    k.dev = v.substring(pos, c); k.id = v.substring(c + 1, e).toInt();
    k.cmd = ""; k.boxCmd = ""; k.ms = 0; k.tries = 0; k.sub = false;
    pos = e + 1;
  }
}

int camLinkIdx(const String& dev) {   // -1 = ไม่รู้จัก
  for (int i = 0; i < camLinkN; i++) if (camLinks[i].dev == dev) return i;
  return -1;
}

// Master: กล่องแจ้งว่ามีกล้อง "CAMHI <รหัสกล้อง>" -> จำไว้และฟัง <topic>/<กล้อง>/cmd
void camLinkHello(uint8_t id, const String& dev) {
  int ix = camLinkIdx(dev);
  CamLink* k = ix >= 0 ? &camLinks[ix] : nullptr;
  if (!k) {
    if (camLinkN >= 4) return;
    k = &camLinks[camLinkN++];
    k->dev = dev; k->cmd = ""; k->boxCmd = ""; k->ms = 0; k->tries = 0; k->sub = false; k->id = id;
    camLinksSave();
  } else if (k->id != id) { k->id = id; camLinksSave(); }
  k->tries = 0;   // กล่องอยู่: ส่งคำสั่งที่ค้างได้อีก
  k->boxCmd = "?";   // กล่องอาจรีเซ็ต (คำสั่งหาย): ส่งคำสั่งล่าสุดให้ใหม่
  if (mqtt.connected() && !k->sub) { mqtt.subscribe(camCmdTopic(dev).c_str()); k->sub = true; }
}

// Master: ส่งคำสั่งล่าสุดของกล้องไปเก็บที่กล่อง จนกล่องตอบ CAMCMDOK
void camLinkLoop() {
  if (!LORA_MASTER || !loraOk) return;
  if (scanStartMs && millis() - scanStartMs < SCAN_WINDOW_MS) return;
  for (int i = 0; i < camLinkN; i++) {
    CamLink& k = camLinks[i];
    if (mqtt.connected() && !k.sub) { mqtt.subscribe(camCmdTopic(k.dev).c_str()); k.sub = true; }
    if (k.cmd == k.boxCmd || k.tries >= 12 || (k.ms && millis() - k.ms < 5000)) continue;
    k.tries++;
    k.ms = millis();
    loraSend("CMD " + String(k.id) + " CAMCMD " + (k.cmd.length() ? k.cmd : String("-")));
    return;
  }
}

void camHandleLine(const String& line) {
  if (line.startsWith("CAMHELLO ")) {
    camDev = line.substring(9);
    camSeenMs = millis();
    RS485.print("CAMOK" + (camCmd.length() ? " " + camCmd : String("")) + "\n");
    if (camCmd.length()) {   // ส่งคำสั่งให้กล้องแล้ว -> แจ้ง Master ให้ล้างคำสั่งบนเว็บ
      camCmdDone = camCmd; camCmdDoneMs = millis();
      boxMsg = "CAMDONE " + camDev + " " + camCmd; boxMsgTries = 0; boxMsgMs = 0;
      Serial.println("CAM: command to camera: " + camCmd);
      camCmd = "";
    }
    if (!camHiMs || millis() - camHiMs > 600000UL) { camHiMs = millis(); loraSend("CAMHI " + camDev); }   // แจ้ง Master ว่ามีกล้อง
    return;
  }
  if (line.startsWith("IMG ")) {   // กล้องจะส่งรูป: "IMG <ไบต์>"
    uint32_t n = line.substring(4).toInt();
    if (imgReady) { RS485.print("IMGNO\n"); return; }   // รูปก่อนหน้ายังส่ง LoRa ไม่เสร็จ: ข้ามรูปนี้
    free(imgBuf); imgBuf = nullptr;
    if (n > 0 && n <= IMG_MAX) imgBuf = (uint8_t*)malloc(n);
    if (!imgBuf) { RS485.print("IMGNO\n"); return; }
    imgLen = n; imgGot = 0;
    RS485.print("IMGOK\n");
    return;
  }
  if (line.startsWith("B ")) {     // "B <idx> <n> <xor>" แล้วตามด้วยข้อมูลดิบ n ไบต์
    int a = line.indexOf(' ', 2), b = line.indexOf(' ', a + 1);
    if (!imgBuf || a < 0 || b < 0) return;
    rxBlockIdx = line.substring(2, a).toInt();
    rxBlockN = line.substring(a + 1, b).toInt();
    rxBlockX = line.substring(b + 1).toInt();
    if (rxBlockN == 0 || rxBlockN > IMG_BLOCK) { rxBlockIdx = -1; return; }
    rxBlockFill = 0;
    rxBlockMs = millis();
    return;
  }
  if (!line.startsWith("CAM ")) return;
  int star = line.lastIndexOf(" *");
  if (star < 0) return;
  uint8_t x = 0;
  for (int i = 0; i < star; i++) x ^= (uint8_t)line[i];
  if (strtol(line.substring(star + 2).c_str(), nullptr, 16) != x) { Serial.println("CAM: bad checksum"); return; }
  String body = line.substring(0, star);
  RS485.print("CAMACK\n");
  camSeenMs = millis();
  if (body != camLast) { camLast = body; camPending = body; camTries = 0; camSentMs = 0; }
  Serial.println("CAM: " + body);
}

void camBlockDone() {
  uint8_t x = 0;
  for (uint16_t i = 0; i < rxBlockN; i++) x ^= rxBlock[i];
  uint32_t off = (uint32_t)rxBlockIdx * IMG_BLOCK;
  if (x == rxBlockX && imgBuf && off + rxBlockN <= imgLen) {
    memcpy(imgBuf + off, rxBlock, rxBlockN);
    if (off + rxBlockN > imgGot) imgGot = off + rxBlockN;
    RS485.print("BK " + String(rxBlockIdx) + "\n");
    if (imgGot >= imgLen) {
      imgReady = true; imgDev = camDev; imgSeq = 0; imgTries = 0; imgSentMs = 0; imgStartMs = millis();
      imgChunks = (imgLen + IMG_CHUNK - 1) / IMG_CHUNK;
      Serial.printf("CAM: photo %lu bytes -> %u LoRa chunks\n", imgLen, imgChunks);
    }
  } else {
    RS485.print("BE " + String(rxBlockIdx) + "\n");
  }
  rxBlockIdx = -1;
}

void imgDone(const char* why) {
  Serial.printf("CAM: photo %s (%lu s)\n", why, (millis() - imgStartMs) / 1000);
  free(imgBuf); imgBuf = nullptr; imgReady = false;
}

// กล่อง -> Master: ส่งรูปทีละชิ้น รอ IMGK แต่ละชิ้น (ส่งซ้ำทุก 1.6 วินาที สูงสุด 10 ครั้ง)
void imgSendLoop() {
  if (!imgReady || camPending.length()) return;   // ส่งผลตัวเลขก่อน
  if (wifiFallback && mqtt.connected()) {          // โหมด WiFi สำรอง: ส่งรูปขึ้น MQTT เอง
    String t = cfg.mqttTopic + "/" + imgDev + "/plantcam/image";
    bool ok = mqtt.beginPublish(t.c_str(), imgLen, false) && mqtt.write(imgBuf, imgLen) == imgLen && mqtt.endPublish();
    imgDone(ok ? "sent over WiFi" : "WiFi send failed");
    return;
  }
  if (!loraOk || (imgSentMs && millis() - imgSentMs < 1600)) return;
  if (imgTries >= 10) { imgDone("aborted (no IMGK)"); return; }
  imgTries++;
  imgSentMs = millis();
  if (imgSeq == 0) { loraSend("IMGS " + imgDev + " " + String(imgLen)); return; }
  uint32_t off = (uint32_t)(imgSeq - 1) * IMG_CHUNK;
  size_t n = min((uint32_t)IMG_CHUNK, imgLen - off), olen = 0;
  char b64[IMG_CHUNK * 4 / 3 + 8];
  mbedtls_base64_encode((unsigned char*)b64, sizeof(b64), &olen, imgBuf + off, n);
  b64[olen] = 0;
  loraSend("IMG " + String(imgSeq) + " " + b64);
}

// Master: รับชิ้นรูป "IMG <k> <base64>" ต่อกันจนครบ แล้วส่ง <topic>/<กล้อง>/plantcam/image
void masterImgChunk(uint8_t fromId, const String& msg) {
  int sp = msg.indexOf(' ', 4);
  if (sp < 0) return;
  uint16_t k = msg.substring(4, sp).toInt();
  if (mImg && fromId == mImgFrom && k == mImgNext) {
    String b = msg.substring(sp + 1);
    size_t olen = 0;
    if (mbedtls_base64_decode(mImg + mImgGot, mImgLen - mImgGot, &olen, (const unsigned char*)b.c_str(), b.length()) == 0) {
      mImgGot += olen;
      mImgNext++;
      if (mImgGot >= mImgLen) {
        String t = cfg.mqttTopic + "/" + mImgDev + "/plantcam/image";
        bool ok = mqtt.connected() && mqtt.beginPublish(t.c_str(), mImgLen, false);
        for (uint32_t o = 0; ok && o < mImgLen; o += 1024) {
          uint32_t n = min((uint32_t)1024, mImgLen - o);
          ok = mqtt.write(mImg + o, n) == n;
        }
        ok = ok && mqtt.endPublish();
        Serial.printf("IMG %s -> MQTT %s (%lu bytes)\n", mImgDev.c_str(), ok ? "OK" : "FAIL", mImgLen);
        imgDbg = "done " + mImgDev + " " + String(mImgLen) + " mqtt=" + String(ok ? "ok" : "FAIL");
        free(mImg); mImg = nullptr;
      }
    }
  }
  if (k < mImgNext || (!mImg && k + 1 == mImgNext)) {   // รับแล้ว (รวมชิ้นที่ส่งซ้ำ) -> ตอบรับ
    delay(REPLY_BASE_MS);   // รอกล่องกลับเข้าโหมดรับ (30ms ไม่พอ)
    loraSend("CMD " + String(fromId) + " IMGK " + String(k));
  }
}

// Slave (กล่องกล้อง): รับผลจากกล้องทาง UART แล้วส่งต่อทาง LoRa จนกว่า Master ตอบ CAMOK
void camLoop() {
  if (!camMode) return;   // เครื่องลูกปกติ / Master: ไม่มีกล้อง
  static String buf;
  if (rxBlockIdx >= 0 && millis() - rxBlockMs > 1000) rxBlockIdx = -1;   // บล็อกขาด: กล้องจะส่งซ้ำ
  while (RS485.available()) {
    if (rxBlockIdx >= 0) {
      rxBlock[rxBlockFill++] = RS485.read();
      if (rxBlockFill >= rxBlockN) camBlockDone();
      continue;
    }
    char ch = RS485.read();
    if (ch == '\n') { camHandleLine(buf); buf = ""; }
    else if (ch != '\r' && buf.length() < 300) buf += ch;
  }
  if (boxMsg.length() && loraOk && (!boxMsgMs || millis() - boxMsgMs > 5000UL + cfg.loraAddr * 300UL)) {
    if (++boxMsgTries > 12) boxMsg = "";
    else { boxMsgMs = millis(); loraSend(boxMsg); }
  }
  imgSendLoop();
  if (!camPending.length()) return;
  if (wifiFallback && mqtt.connected()) {   // โหมด WiFi สำรอง: ส่งขึ้น MQTT เอง
    if (camPublish(camPending, cfg.devId)) { camPending = ""; camOkMs = millis(); }
    return;
  }
  if (!loraOk || (camSentMs && millis() - camSentMs < 15000UL + cfg.loraAddr * 500UL)) return;
  if (camTries >= 20) { camPending = ""; Serial.println("CAM: Master did not confirm, drop"); return; }
  camTries++;
  camSentMs = millis();
  loraSend(camPending);
}

void setNodeSoil(uint8_t id, const float* v) {
  for (int i = 0; i < nodeCount; i++)
    if (nodes[i].id == id) memcpy(nodes[i].soil, v, sizeof(nodes[i].soil));
}

String soilPong() {   // " sm st ec ph n p k sm2 st2" ต่อท้าย PONG
  String o;
  for (int i = 0; i < 9; i++) o += " " + String(soilVal[i], i == 3 ? 2 : 1);   // pH ทศนิยม 2 ตำแหน่ง
  return o;
}

// Master: ส่ง PING ถามทุกเครื่องใน CH เดียวกัน
void loraScan() {
  nodeCount = 0;
  scanStartMs = millis();
  loraSend("PING");
}

void loraHandleRx() {
  if (!loraOk) return;
  // ตรวจสถานะรับจากชิปผ่าน SPI ทุก 20ms (ไม่พึ่งขา DIO1)
  static uint32_t lastPoll = 0;
  if (!loraFlag) {
    if (millis() - lastPoll < 20) return;
    lastPoll = millis();
    if (!(radio.getIrqStatus() & (RADIOLIB_SX128X_IRQ_RX_DONE | RADIOLIB_SX128X_IRQ_CRC_ERROR))) return;
  }
  loraFlag = false;
  String data;
  float rssi = radio.getRSSI(), snr = radio.getSNR();   // อ่านความแรงก่อน readData
  int st = radio.readData(data);
  if (st == RADIOLIB_ERR_NONE && data.length() == 0) {
    loraStartRx();   // DIO1 กระตุกตอนรีเซ็ตโมดูล ไม่ใช่แพ็กเก็ตจริง
    return;
  }
  static String lastData;
  static uint32_t lastDataMs = 0;
  if (st == RADIOLIB_ERR_NONE && data == lastData && millis() - lastDataMs < 1500) {
    loraStartRx();   // แพ็กเก็ตซ้ำจากการส่งซ้ำ (retry)
    return;
  }
  if (st == RADIOLIB_ERR_NONE) { lastData = data; lastDataMs = millis(); }
  if (st == RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa RX : %s (RSSI %.1f dBm, SNR %.1f dB)\n", data.c_str(), rssi, snr);
    addRxLog(data, rssi, snr);
    String json = "{\"data\":\"" + jsonEscape(data) + "\",\"rssi\":" + String(rssi, 1) +
                  ",\"snr\":" + String(snr, 1) + "}";
    mqttPublish("lora", json);

    // แยกแพ็กเก็ต "<id>|<devId>|<msg>"
    int a = data.indexOf('|'), b = data.indexOf('|', a + 1);
    if (a > 0 && b > a) {
      uint8_t fromId = data.substring(0, a).toInt();
      String fromDev = data.substring(a + 1, b);
      String msg = data.substring(b + 1);
      if (!LORA_MASTER && fromId == 0) masterHeard(fromDev);   // ได้ยิน Master -> ใช้ LoRa ตามปกติ
      // Slave: คำสั่งจาก Master "CMD <id> VALVE OPEN|CLOSE"
      if (!LORA_MASTER && msg.startsWith("CMD ")) {
        int sp = msg.indexOf(' ', 4);
        int target = msg.substring(4, sp).toInt();
        String c = sp > 0 ? msg.substring(sp + 1) : "";
        if (sp > 0 && target == cfg.loraAddr) {
          Serial.println("LoRa CMD: " + c);
          if (c.startsWith("CAMCMD ")) {   // คำสั่งจากเว็บถึงกล้อง ("-" = ไม่มีคำสั่ง)
            String x = c.substring(7);
            if (!(x == camCmdDone && millis() - camCmdDoneMs < 600000UL)) camCmd = (x == "-") ? "" : x;   // กันคำสั่งเดิมซ้ำ
            delay(REPLY_BASE_MS);
            loraSend("CAMCMDOK " + x);
            return;
          }
          if (c == "DONEOK") { boxMsg = ""; loraStartRx(); return; }
          if (c.startsWith("IMGK ")) {   // Master รับชิ้นรูปแล้ว
            if (imgReady && c.substring(5).toInt() == imgSeq) {
              imgSeq++; imgTries = 0;
              imgSentMs = millis() - 1450;   // ส่งชิ้นถัดไปหลัง 150ms (รอ Master กลับเข้าโหมดรับ)
              if (imgSeq > imgChunks) imgDone("sent over LoRa");
            }
            loraStartRx();
            return;
          }
          if (c == "CAMOK") {   // Master ส่งผลกล้องขึ้น MQTT แล้ว
            camPending = "";
            camOkMs = millis();
            loraStartRx();
            return;
          }
          if (c == "WIFI ON" || c == "WIFI OFF") {
            wifiReq = (c == "WIFI ON") ? 1 : -1;
            delay(REPLY_BASE_MS);   // รอ Master กลับเข้าโหมดรับ
            loraSend(c);            // ตอบรับคำสั่ง
            return;
          }
          if (c.startsWith("AUTO ")) {
            setAutoMode(c == "AUTO ON");
            delay(REPLY_BASE_MS);   // รอ Master กลับเข้าโหมดรับ
            loraSend("IN " + String(in1) + " " + String(in2) + " " + String(autoMode ? 1 : 0));   // ตอบรับ + แจ้งโหมด
            return;
          }
          if (c == "VALVE OPEN") valveCmd(true);
          else if (c == "VALVE CLOSE") valveCmd(false);
          delay(REPLY_BASE_MS);   // รอ Master กลับเข้าโหมดรับ
          loraSend(String("VALVE ") + valveName(valveState));   // ตอบรับคำสั่ง
          return;
        }
      }
      if (!LORA_MASTER && msg == "PING") {
        // Slave ตอบกลับ พร้อมความแรงที่ได้ยิน Master (หน่วงตาม ID กันชนกัน)
        delay(REPLY_BASE_MS + cfg.loraAddr * REPLY_SLOT_MS);   // ตอบตามลำดับ ID (รอให้ Master กลับเข้าโหมดรับก่อน)
        // "PONG <rssi heard> <temp> <hum>" (nan = sensor read failed)
        loraSend("PONG " + String(rssi, 1) + " " + String(curTemp, 1) + " " + String(curHum, 1) +
                 " " + String(in1) + " " + String(in2) + " " + String((int)valveState) + soilPong() + " " + String(autoMode ? 1 : 0));
        return;  // loraSend เรียก startReceive แล้ว
      }
      if (LORA_MASTER && msg.startsWith("PONG ")) {
        float v[16];
        for (float& x : v) x = NAN;
        int pos = 5;
        for (int k = 0; k < 16 && pos > 0 && pos <= (int)msg.length(); k++) {
          int sp = msg.indexOf(' ', pos);
          String tok = msg.substring(pos, sp < 0 ? msg.length() : sp);
          if (tok.length() && tok != "nan") v[k] = tok.toFloat();
          pos = sp < 0 ? -1 : sp + 1;
        }
        updateNode(fromId, fromDev, rssi, snr, v[0], v[1], v[2]);
        setNodeInputs(fromId, v[3], v[4]);
        if (!isnan(v[5])) setNodeValve(fromId, (int)v[5]);
        setNodeSoil(fromId, v + 6);
        setNodeAuto(fromId, v[15]);
      } else if (LORA_MASTER && msg.startsWith("CAMHI ")) {
        updateNode(fromId, fromDev, rssi, snr, NAN, NAN, NAN);
        camLinkHello(fromId, msg.substring(6));
      } else if (LORA_MASTER && msg.startsWith("CAMCMDOK ")) {
        String x = msg.substring(9);
        for (int i = 0; i < camLinkN; i++)
          if (camLinks[i].id == fromId) { camLinks[i].boxCmd = (x == "-") ? "" : x; camLinks[i].tries = 0; }
      } else if (LORA_MASTER && msg.startsWith("CAMDONE ")) {
        // กล่องส่งคำสั่งให้กล้องแล้ว -> ล้างคำสั่งบนเว็บ (เหมือนกล้องล้างเองตอนใช้ WiFi)
        int sp = msg.indexOf(' ', 8);
        String dev = sp > 0 ? msg.substring(8, sp) : msg.substring(8);
        int ix = camLinkIdx(dev);
        if (ix >= 0) { camLinks[ix].cmd = ""; camLinks[ix].boxCmd = ""; }
        if (mqtt.connected()) mqtt.publish(camCmdTopic(dev).c_str(), (const uint8_t*)"", 0, true);
        delay(REPLY_BASE_MS);
        loraSend("CMD " + String(fromId) + " DONEOK");
      } else if (LORA_MASTER && msg.startsWith("IMGS ")) {
        // เริ่มรูปใหม่: "IMGS <รหัสกล้อง> <ไบต์>"
        int sp = msg.indexOf(' ', 5);
        uint32_t n = sp > 0 ? msg.substring(sp + 1).toInt() : 0;
        free(mImg); mImg = nullptr;
        if (n > 0 && n <= IMG_MAX) mImg = (uint8_t*)malloc(n);
        imgDbg = "IMGS n=" + String(n) + " alloc=" + String(mImg ? "ok" : "FAIL") + " heap=" + String(ESP.getMaxAllocHeap());
        if (mImg) {
          mImgLen = n; mImgGot = 0; mImgNext = 1; mImgFrom = fromId; mImgDev = msg.substring(5, sp);
          delay(REPLY_BASE_MS);   // รอกล่องกลับเข้าโหมดรับ (30ms ไม่พอ)
          loraSend("CMD " + String(fromId) + " IMGK 0");
        }
      } else if (LORA_MASTER && msg.startsWith("IMG ")) {
        masterImgChunk(fromId, msg);
      } else if (LORA_MASTER && msg.startsWith("CAM ")) {
        // ผลกล้อง AI จากกล่องกล้อง -> <topic>/<รหัสกล้อง>/plantcam แล้วตอบ CAMOK
        updateNode(fromId, fromDev, rssi, snr, NAN, NAN, NAN);
        static String lastCam;
        String dev;
        bool ok = msg == lastCam;                      // ส่งซ้ำ (ไม่ได้ยิน CAMOK): ไม่ต้องส่ง MQTT อีก
        if (!ok && !camJson(msg, fromDev, dev).length()) ok = true;   // ข้อมูลเสีย: ตอบรับเพื่อหยุดส่งซ้ำ
        else if (!ok && camPublish(msg, fromDev)) { ok = true; lastCam = msg; }
        camDbg += " ack=" + String(ok ? 1 : 0) + " t=" + String(millis() / 1000);
        if (ok) {
          delay(REPLY_BASE_MS);   // รอกล่องกลับเข้าโหมดรับ
          loraSend("CMD " + String(fromId) + " CAMOK");
        }
      } else if (LORA_MASTER && msg.startsWith("VALVE ")) {
        updateNode(fromId, fromDev, rssi, snr, NAN, NAN, NAN);
        setNodeValve(fromId, valveFromName(msg.substring(6)));
      } else if (LORA_MASTER && msg.startsWith("IN ")) {
        updateNode(fromId, fromDev, rssi, snr, NAN, NAN, NAN);
        int sp = msg.indexOf(' ', 3), sp2 = sp > 0 ? msg.indexOf(' ', sp + 1) : -1;
        setNodeInputs(fromId, msg.substring(3, sp).toFloat(), sp > 0 ? msg.substring(sp + 1, sp2 < 0 ? msg.length() : sp2).toFloat() : NAN);
        if (sp2 > 0) setNodeAuto(fromId, msg.substring(sp2 + 1).toFloat());
      } else if (LORA_MASTER) {
        updateNode(fromId, fromDev, rssi, snr, NAN);   // เครื่องที่ส่ง heartbeat มา
      }
      if (LORA_MASTER && !msg.startsWith("IMG") && !msg.startsWith("CAM")) publishNode(fromId, msg);   // ส่งต่อข้อมูล Slave ไป MQTT
    }
  } else if (st == RADIOLIB_ERR_CRC_MISMATCH) {
    Serial.println("LoRa RX : CRC error");
  }
  loraStartRx();
}

// ---------- MQTT ----------
// คำสั่งจาก MQTT topic <topic>/<devId>/cmd
//   "scan"  : ส่ง PING ถามเครื่องลูกทั้งหมด แล้วตอบรายชื่อที่ <topic>/<devId>/nodes เมื่อครบเวลาสแกน
//   "nodes" : ตอบรายชื่อเครื่องลูกที่รู้จักตอนนี้ทันที
//   "valve <id> open|close" : สั่งวาล์วเครื่องลูกผ่าน LoRa
bool mqttScanPending = false, mqttNodesNow = false, scanReportDue = false;
String mqttValveCmd, mqttAutoCmd, mqttWifiCmd, slaveValveCmd;

String nodesJson() {
  uint32_t now = millis();
  String j = "{\"master\":\"" + jsonEscape(cfg.devId) + "\",\"mac\":\"" + macId() + "\",\"count\":" + String(nodeCount) + ",\"nodes\":[";
  for (int i = 0; i < nodeCount; i++) {
    const Node& n = nodes[i];
    if (i) j += ",";
    j += "{\"id\":" + String(n.id) + ",\"dev\":\"" + jsonEscape(n.devId) + "\",\"rssiM\":" + fnum(n.rssiMaster) +
         ",\"rssiN\":" + fnum(n.rssiNode) + ",\"temp\":" + fnum(n.temp) + ",\"hum\":" + fnum(n.hum) +
         ",\"valve\":\"" + (n.valve >= 0 ? valveName(n.valve) : "") + "\",\"ago\":" + String((now - n.t) / 1000) + "}";
  }
  return j + "]}";
}

void mqttOnMessage(char* topic, byte* payload, unsigned int len) {
  String c;
  for (unsigned int i = 0; i < len && i < 64; i++) c += (char)payload[i];
  c.trim();
  if (LORA_MASTER) {   // คำสั่งของกล้องที่อยู่หลังกล่อง -> ส่งต่อทาง LoRa
    for (int i = 0; i < camLinkN; i++)
      if (String(topic) == camCmdTopic(camLinks[i].dev)) {
        if (camLinks[i].cmd != c) { camLinks[i].cmd = c; camLinks[i].tries = 0; camLinks[i].ms = 0; }
        Serial.println("CAM cmd " + camLinks[i].dev + ": '" + c + "'");
        return;
      }
  }
  Serial.println("MQTT cmd: " + c);
  String lc = c; lc.toLowerCase();
  // รับได้ทั้ง "scan" และ JSON เช่น {"cmd":"scan"}
  if (lc.startsWith("{")) {
    int k = lc.indexOf("\"cmd\""), q1 = lc.indexOf('"', lc.indexOf(':', k) + 1), q2 = lc.indexOf('"', q1 + 1);
    if (k >= 0 && q1 > 0 && q2 > q1) { c = c.substring(q1 + 1, q2); lc = c; lc.toLowerCase(); }
  }
#if !LORA_MASTER
  // Slave: รับคำสั่งจาก topic ตัวเอง ("valve open") หรือจาก topic ของ Master ("valve <LoRa ID ตัวเอง> open")
  // -> ใช้ตอนโหมด WiFi สำรอง เมื่อ Master ส่งคำสั่งทาง LoRa มาไม่ถึง
  bool viaMaster = String(topic) != cfg.mqttTopic + "/" + cfg.devId + "/cmd";
  int s1 = lc.indexOf(' ');
  if (s1 < 0) return;
  String verb = lc.substring(0, s1), rest = lc.substring(s1 + 1);
  rest.trim();
  int s2 = rest.indexOf(' ');
  if (s2 > 0) {
    if (rest.substring(0, s2).toInt() != cfg.loraAddr) return;   // คำสั่งของเครื่องลูกตัวอื่น
    rest = rest.substring(s2 + 1); rest.trim();
  } else if (viaMaster) return;                                    // คำสั่งของ Master เอง
  if (verb == "valve" && (rest == "open" || rest == "close")) slaveValveCmd = rest;
  else if (verb == "auto" && (rest == "on" || rest == "off")) mqttAutoCmd = "auto " + rest;
  else if (verb == "wifi" && (rest == "on" || rest == "off")) mqttWifiCmd = "wifi " + rest;
  return;
#endif
  if (lc == "scan") mqttScanPending = true;
  else if (lc == "nodes") mqttNodesNow = true;
  else if (lc.startsWith("valve ")) mqttValveCmd = lc;
  else if (lc.startsWith("auto ")) mqttAutoCmd = lc;
  else if (lc.startsWith("wifi ")) mqttWifiCmd = lc;   // "wifi on|off" หรือ (Master) "wifi <id> on|off"   // "auto on|off" หรือ (Master) "auto <id> on|off"
}

void mqttCmdLoop() {
  if (slaveValveCmd.length()) {   // Slave: สั่งวาล์วทาง WiFi
    bool open = slaveValveCmd == "open";
    slaveValveCmd = "";
    valveCmd(open);
    publishSelfData();
  }
  if (mqttScanPending && loraOk && !(scanStartMs && millis() - scanStartMs < SCAN_WINDOW_MS)) {
    mqttScanPending = false;
    loraScan();
    mqttPublish("scan", "{\"scanning\":true,\"windowMs\":" + String(SCAN_WINDOW_MS) + "}");
    mqttNodesNow = false;
    scanReportDue = true;
  }
  if (scanReportDue && millis() - scanStartMs >= SCAN_WINDOW_MS) {
    scanReportDue = false;
    mqttPublish("nodes", nodesJson());
  }
  if (mqttNodesNow) { mqttNodesNow = false; mqttPublish("nodes", nodesJson()); }
  if (mqttWifiCmd.length()) {
    String rest = mqttWifiCmd.substring(5); rest.trim();
    mqttWifiCmd = "";
    int sp = rest.indexOf(' ');
    if (sp < 0) {
      if (rest == "on" || rest == "off") wifiReq = rest == "on" ? 1 : -1;
    } else if (LORA_MASTER && loraOk) {
      int id = rest.substring(0, sp).toInt();
      String d = rest.substring(sp + 1);
      if (id >= 0 && id <= LORA_MAX_ID && (d == "on" || d == "off"))
        loraSend("CMD " + String(id) + " WIFI " + (d == "on" ? "ON" : "OFF"));
    }
  }
  if (mqttAutoCmd.length()) {
    String a = mqttAutoCmd; mqttAutoCmd = "";
    String rest = a.substring(5); rest.trim();
    int sp = rest.indexOf(' ');
    if (sp < 0) {   // "auto on|off" -> เครื่องนี้
      if (rest == "on" || rest == "off") setAutoMode(rest == "on");
    } else if (LORA_MASTER && loraOk) {   // "auto <id> on|off" -> สั่งเครื่องลูกผ่าน LoRa
      int id = rest.substring(0, sp).toInt();
      String d = rest.substring(sp + 1);
      if (id >= 0 && id <= LORA_MAX_ID && (d == "on" || d == "off"))
        loraSend("CMD " + String(id) + " AUTO " + (d == "on" ? "ON" : "OFF"));
    }
  }
  if (mqttValveCmd.length()) {
    int a = mqttValveCmd.indexOf(' '), b = mqttValveCmd.indexOf(' ', a + 1);
    int id = mqttValveCmd.substring(a + 1, b).toInt();
    String d = b > 0 ? mqttValveCmd.substring(b + 1) : "";
    mqttValveCmd = "";
    if (loraOk && b > 0 && id >= 0 && id <= LORA_MAX_ID && (d == "open" || d == "close"))
      loraSend("CMD " + String(id) + " VALVE " + (d == "open" ? "OPEN" : "CLOSE"));
  }
}

void mqttLoop() {
  if (cfg.mqttHost.isEmpty() || WiFi.status() != WL_CONNECTED) return;
  static unsigned long lastTry = 0;
  if (!mqtt.connected()) {
    if (millis() - lastTry < 5000) return;
    lastTry = millis();
    String cid = "smart-pcat-" + cfg.devId;
    bool ok = cfg.mqttUser.length()
                ? mqtt.connect(cid.c_str(), cfg.mqttUser.c_str(), cfg.mqttPass.c_str())
                : mqtt.connect(cid.c_str());
    Serial.printf("MQTT connect %s:%u %s\n", cfg.mqttHost.c_str(), cfg.mqttPort, ok ? "OK" : "FAIL");
    if (!ok) return;
    String ct = cfg.mqttTopic + "/" + cfg.devId + "/cmd";
    mqtt.subscribe(ct.c_str());
    Serial.println("MQTT subscribe " + ct);
    for (int i = 0; i < camLinkN; i++) camLinks[i].sub = false;   // ฟัง cmd ของกล้องใหม่ (camLinkLoop)
    if (!LORA_MASTER) {   // Slave: ฟังคำสั่งที่เซิร์ฟเวอร์ส่งให้ Master ด้วย (ยังไม่รู้รหัส Master = ฟังทุกเครื่อง)
      String mt = cfg.mqttTopic + "/" + (cfg.masterDev.length() ? cfg.masterDev : String("+")) + "/cmd";
      mqtt.subscribe(mt.c_str());
      Serial.println("MQTT subscribe " + mt);
    }
  }
  mqtt.loop();
  mqttCmdLoop();
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus >= DATA_SEND_MS || lastStatus == 0) {
    lastStatus = millis();
    publishMode(cfg.devId, autoMode ? 1 : 0);
    String json = "{\"id\":\"" + cfg.devId + "\",\"mac\":\"" + macId() + "\",\"role\":\"" + (LORA_MASTER ? "master" : "slave") + "\",\"ip\":\"" + WiFi.localIP().toString() +
                  "\",\"rssi\":" + WiFi.RSSI() + ",\"lora\":" + (loraOk ? "true" : "false") +
                  ",\"temp\":" + fnum(curTemp) + ",\"hum\":" + fnum(curHum) + ",\"in1\":" + String(in1) + ",\"in2\":" + String(in2) + ",\"auto\":" + String(autoMode ? 1 : 0) + ",\"ps\":" + String(POWER_SAVE ? 1 : 0) +
                  ",\"soil\":" + soilJson(soilVal) +
                  ",\"fallback\":" + (wifiFallback ? "true" : "false") +
                  ",\"uptime\":" + (millis() / 1000) + "}";
    mqttPublish("status", json);
    publishSelfData();   // Slave: สถานะวาล์ว + ข้อมูลแปลง
  }
}

// ---------- OTA ----------
// 1) ผ่านเว็บ: เลือกไฟล์ .bin ที่หน้า http://<IP>/ (หรือ 192.168.4.1 ในโหมดตั้งค่า)
// 2) ผ่าน Arduino IDE: Tools > Port > Network port "Smart-PCAT-<รหัสเครื่อง>"
bool otaStarted = false;

String otaForm() {
  return "<fieldset><legend>อัปเดตเฟิร์มแวร์ (OTA)</legend><small>เวอร์ชันปัจจุบัน " FW_VERSION
         "</small><form method='POST' action='/update' enctype='multipart/form-data'>"
         "<input type='file' name='fw' accept='.bin' required>"
         "<button type='submit' style='background:#d60'>อัปโหลดเฟิร์มแวร์</button></form></fieldset>";
}

void handleUpdateDone() {
  bool ok = !Update.hasError();
  server.send(200, "text/html; charset=utf-8",
              ok ? "<meta charset='utf-8'><h2>อัปเดตสำเร็จ กำลังรีสตาร์ท...</h2>"
                 : "<meta charset='utf-8'><h2>อัปเดตล้มเหลว</h2><a href='/'>กลับ</a>");
  if (ok) { delay(1500); ESP.restart(); }
}

void handleUpdateUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Serial.printf("OTA web: %s\n", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) Serial.printf("OTA web OK: %u bytes\n", up.totalSize);
    else Update.printError(Serial);
  }
}

String jsonEscape(const String& s) {
  String o;
  for (char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

String fnum(float v) { return isnan(v) ? String("null") : String(v, 2); }

// GET /lora.json : ข้อมูลรับล่าสุด + ผลสแกน
void handleLoraJson() {
  uint32_t now = millis();
  String j = "{\"ok\":" + String(loraOk ? "true" : "false") + ",\"id\":" + cfg.loraAddr +
             ",\"ch\":" + cfg.loraCh + ",\"temp\":" + fnum(curTemp) + ",\"hum\":" + fnum(curHum) +
             ",\"dhtAgo\":" + (dhtOkMs ? String((now - dhtOkMs) / 1000) : String("null")) + ",\"dhtFail\":" + dhtFailTotal + ",\"dhtReinit\":" + dhtReinits +
             ",\"img\":{\"len\":" + String(mImgLen) + ",\"got\":" + String(mImgGot) + ",\"next\":" + String(mImgNext) + ",\"heap\":" + String(ESP.getMaxAllocHeap()) + ",\"dbg\":\"" + imgDbg + "\",\"cam\":\"" + camDbg + "\",\"up\":" + String(millis() / 1000) + ",\"links\":\"" + [](){ String v; for (int i = 0; i < camLinkN; i++) v += camLinks[i].dev + "@" + String(camLinks[i].id) + " cmd=" + camLinks[i].cmd + " box=" + camLinks[i].boxCmd + "; "; return v; }() + "\"}" +
             ",\"cam\":" + (camMode ? "{\"dev\":\"" + camDev + "\",\"ago\":" + (camSeenMs ? String((now - camSeenMs) / 1000) : String("null")) +
                                       ",\"pending\":" + (camPending.length() ? "true" : "false") + ",\"tries\":" + camTries + "}" : String("null")) +
             ",\"in1\":" + String(in1) + ",\"in2\":" + String(in2) + ",\"auto\":" + String(autoMode ? 1 : 0) + ",\"soil\":" + soilJson(soilVal) + ",\"soilBaud\":" + String(soilBaud) + ",\"mhz\":" + String(loraFreqMHz(), 0) +
             ",\"total\":" + rxTotal + ",\"txOk\":" + txOkCount + ",\"txFail\":" + txFailCount + ",\"txCode\":" + lastTxCode + ",\"irq\":" + radio.getIrqStatus() + ",\"scanning\":" +
             ((scanStartMs && now - scanStartMs < SCAN_WINDOW_MS) ? "true" : "false") + ",\"log\":[";
  for (int k = 0; k < rxLogCount; k++) {
    const RxLog& r = rxLog[(rxLogHead - 1 - k + RX_LOG_SIZE) % RX_LOG_SIZE];
    if (k) j += ",";
    j += "{\"ago\":" + String((now - r.t) / 1000) + ",\"data\":\"" + jsonEscape(r.data) +
         "\",\"rssi\":" + fnum(r.rssi) + ",\"snr\":" + fnum(r.snr) + "}";
  }
  j += "],\"nodes\":[";
  for (int i = 0; i < nodeCount; i++) {
    if (i) j += ",";
    j += "{\"id\":" + String(nodes[i].id) + ",\"dev\":\"" + jsonEscape(nodes[i].devId) +
         "\",\"rssiM\":" + fnum(nodes[i].rssiMaster) + ",\"snrM\":" + fnum(nodes[i].snrMaster) +
         ",\"rssiN\":" + fnum(nodes[i].rssiNode) + ",\"temp\":" + fnum(nodes[i].temp) +
         ",\"hum\":" + fnum(nodes[i].hum) + ",\"auto\":" + String(nodes[i].autoM) + ",\"in1\":" + String(nodes[i].in1) +
         ",\"in2\":" + String(nodes[i].in2) + ",\"soil\":" + soilJson(nodes[i].soil) + ",\"valve\":\"" +
         (nodes[i].valve >= 0 ? valveName(nodes[i].valve) : "") + "\",\"ago\":" + String((now - nodes[i].t) / 1000) + "}";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

// POST /scan
// POST /cmd?id=<n>&do=open|close : Master สั่งวาล์วของ Slave ผ่าน LoRa
void handleCmd() {
  int id = server.arg("id").toInt();
  String d = server.arg("do");
  if (!LORA_MASTER || !loraOk || id < 0 || id > LORA_MAX_ID ||
      (d != "open" && d != "close" && d != "wifi_on" && d != "wifi_off")) {
    server.send(400, "text/plain", "bad request"); return;
  }
  if (d.startsWith("wifi_")) loraSend("CMD " + String(id) + " WIFI " + (d == "wifi_on" ? "ON" : "OFF"));
  else loraSend("CMD " + String(id) + " VALVE " + (d == "open" ? "OPEN" : "CLOSE"));
  server.send(200, "text/plain", "ok");
}

void handleScan() {
  if (!loraOk) { server.send(503, "text/plain", "LoRa not ready"); return; }
  loraScan();
  server.send(200, "text/plain", "ok");
}

// ส่วนแสดงผล LoRa (ใช้ทั้งหน้าสถานะและหน้าตั้งค่า)
String loraSection() {
  String s =
    "<fieldset><legend>LoRa</legend><div id='lsum'>...</div>";
  if (LORA_MASTER)
    s += "<button id='sb' style='background:#06c' onclick='scan()'>สแกน: ถามว่า ID ไหนใน CH นี้รับได้</button>"
         "<div id='sres'></div>";
  s += "<h4 style='margin:10px 0 4px'>ข้อมูลที่รับล่าสุด</h4><div id='llog'><small>ยังไม่มีข้อมูล</small></div>"
       "</fieldset>"
       "<style>table{width:100%;border-collapse:collapse;font-size:13px}td,th{border-bottom:1px solid #eee;"
       "padding:4px;text-align:left}th{color:#666;font-weight:normal}.g{color:#0a7}.y{color:#c80}.r{color:#d33}"
       ".vb{width:auto;padding:3px 8px;margin:2px;font-size:12px;background:#555}#llog td:nth-child(2){word-break:break-all}</style>"
       "<script>"
       "function q(v){if(v===null)return'-';var c=v>-80?'g':(v>-100?'y':'r');return\"<span class='\"+c+\"'>\"+v+' dBm</span>'}"
       "function th(t,h){return t===null?'<span class=r>N/A</span>':t+' &deg;C / '+h+' %'}"
       "function sl(s){if(!s||s.moist===null)return'-';return 'ชื้น '+s.moist+'% '+s.temp+'&deg;C EC '+s.ec+' pH '+s.ph+' N'+s.n+' P'+s.p+' K'+s.k}"
       "function s2(s){return(!s||s.moist2===null)?'-':'ชื้น '+s.moist2+'% '+s.temp2+'&deg;C'}"
       "function iv(v){return v<0?'-':(v?'<b class=g>ON</b>':'OFF')}"
       "function ins(a,b){return 'IN1: '+iv(a)+' | IN2: '+iv(b)}"
       "function am(a){return a==1?'<b class=g>อัตโนมัติ ON</b> (RELAY1 ON)':(a==0?'อัตโนมัติ OFF':'-')}"
       "function e(s){return s.replace(/[&<>]/g,function(c){return{'&':'&amp;','<':'&lt;','>':'&gt;'}[c]})}"
       "function upd(){fetch('/lora.json').then(function(r){return r.json()}).then(function(d){"
       "document.getElementById('lsum').innerHTML=(d.ok?'โมดูล OK':'<b class=r>ไม่พบโมดูล</b>')+' | ID '+d.id+' | CH '+d.ch+' ('+d.mhz+' MHz) | รับแล้ว '+d.total+' แพ็กเก็ต<br>AM2302: '+th(d.temp,d.hum)+'<br>'+ins(d.in1,d.in2)+'<br>โหมด: '+am(d.auto)+(d.cam?'<br>กล้อง AI: '+(d.cam.dev||'-')+' | ติดต่อล่าสุด '+(d.cam.ago===null?'-':d.cam.ago+' วินาทีก่อน')+(d.cam.pending?' | <b class=r>รอส่ง LoRa (ครั้งที่ '+d.cam.tries+')</b>':' | ส่งแล้ว'):'')+'<br>RS485 '+(d.soilBaud?'('+d.soilBaud+' bps)<br>เซนเซอร์1 (UID1): '+sl(d.soil)+'<br>เซนเซอร์2 (UID2): '+s2(d.soil):'<span class=r>ไม่พบเซนเซอร์</span>');"
       "var h='';d.log.forEach(function(x){h+='<tr><td>'+x.ago+'s</td><td>'+e(x.data)+'</td><td>'+q(x.rssi)+'</td><td>'+x.snr+'</td></tr>'});"
       "document.getElementById('llog').innerHTML=h?'<table><tr><th>เมื่อ</th><th>ข้อมูล</th><th>RSSI</th><th>SNR</th></tr>'+h+'</table>':'<small>ยังไม่มีข้อมูล</small>';"
       "var s=document.getElementById('sres');if(s){var t='';d.nodes.sort(function(a,b){return a.id-b.id}).forEach(function(n){"
       "t+='<tr><td>'+n.id+'</td><td>'+e(n.dev)+'</td><td>'+q(n.rssiM)+'</td><td>'+q(n.rssiN)+'</td><td>'+(n.temp===null?'-':n.temp+'&deg;C '+n.hum+'%')+'</td><td>'+iv(n.in1)+' / '+iv(n.in2)+'<br>'+am(n.auto)+'</td><td>'+sl(n.soil)+'<br>'+s2(n.soil)+'</td><td>'+(VS[n.valve]||'-')+'<br><button class=vb onclick=cmd('+n.id+',1)>เปิด</button><button class=vb onclick=cmd('+n.id+',0)>ปิด</button></td><td>'+n.ago+'s</td></tr>'});"
       "s.innerHTML=(d.scanning?'<small>กำลังสแกน...</small>':'')+(t?'<table><tr><th>ID</th><th>เครื่อง</th><th>Master ได้ยิน</th><th>เครื่องนั้นได้ยิน</th><th>อุณหภูมิ/ชื้น</th><th>IN1/IN2</th><th>ดิน</th><th>วาล์ว</th><th>เมื่อ</th></tr>'+t+'</table>':(d.scanning?'':'<small>ยังไม่พบเครื่องอื่น</small>'));"
       "document.getElementById('sb').disabled=d.scanning}"
       "}).catch(function(){})}"
       "var VS={open:'<b class=g>เปิด</b>',closed:'<b class=r>ปิด</b>',opening:'กำลังเปิด',closing:'กำลังปิด',unknown:'ไม่ทราบ'};"
       "function cmd(id,o){fetch('/cmd?id='+id+'&do='+(o?'open':'close'),{method:'POST'}).then(upd)}"
       "function scan(){fetch('/scan',{method:'POST'}).then(upd)}"
       "upd();setInterval(upd,1500);"
       "</script>";
  return s;
}

String resetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "เปิดไฟ / ปุ่มรีเซ็ต (EN)";
    case ESP_RST_SW:       return "ซอฟต์แวร์ (OTA/restart)";
    case ESP_RST_PANIC:    return "โปรแกรมค้าง (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog ภายใน";
    case ESP_RST_BROWNOUT: return "ไฟตก (brownout)";
    case ESP_RST_USB:      return "USB";
    case ESP_RST_DEEPSLEEP:return "deep sleep";
    default:               return "อื่นๆ (" + String((int)esp_reset_reason()) + ")";
  }
}

// GET /valve.json , POST /valve?cmd=open|close
void handleValveJson() {
  uint32_t left = 0;
  if (valveState == V_OPENING || valveState == V_CLOSING) {
    uint32_t el = millis() - valveStartMs;
    left = el < VALVE_MOVE_MS ? (VALVE_MOVE_MS - el + 999) / 1000 : 0;
  }
  server.send(200, "application/json",
              String("{\"state\":\"") + valveName(valveState) + "\",\"left\":" + left +
                     ",\"relay2\":" + digitalRead(RELAY2_PIN) + "}");
}

void handleValve() {
  String c = server.arg("cmd");
  if (c == "open") valveCmd(true);
  else if (c == "close") valveCmd(false);
  else { server.send(400, "text/plain", "cmd=open|close"); return; }
  handleValveJson();
}

String valveSection() {
  if (LORA_MASTER) return "";
  return "<fieldset><legend>วาล์วน้ำ</legend><div id='vs'>...</div>"
         "<button id='vo' style='background:#0a7' onclick=\"vc('open')\">เปิดวาล์ว</button>"
         "<button id='vcl' style='background:#d33' onclick=\"vc('close')\">ปิดวาล์ว</button></fieldset>"
         "<script>var VN={open:'<b class=g>เปิดอยู่</b>',closed:'<b class=r>ปิดอยู่</b>',opening:'กำลังเปิด...',closing:'กำลังปิด...',unknown:'ไม่ทราบ (ยังไม่ได้สั่ง)'};"
         "function vshow(d){var m=d.state=='opening'||d.state=='closing';"
         "document.getElementById('vs').innerHTML='สถานะ: '+VN[d.state]+(m?' (อีก '+d.left+' วินาที)':'')+' | RELAY2: '+(d.relay2?'<b class=g>ON</b>':'OFF');"
         "document.getElementById('vo').disabled=m;document.getElementById('vcl').disabled=m}"
         "function vupd(){fetch('/valve.json').then(function(r){return r.json()}).then(vshow).catch(function(){})}"
         "function vc(c){fetch('/valve?cmd='+c,{method:'POST'}).then(function(r){return r.json()}).then(vshow)}"
         "vupd();setInterval(vupd,1000);</script>";
}

// ---------- สอบเทียบ pH ด้วยน้ำยามาตรฐาน (Slave) ----------
String phSection() {
  if (LORA_MASTER) return "";
  return String("<fieldset><legend>สอบเทียบ pH (น้ำยามาตรฐาน)</legend>"
    "ค่าดิบ: <b id=phr>-</b> | pH: <b id=phv>-</b><br><small id=phf></small>"
    "<p><small>ล้างแท่งวัดด้วยน้ำกลั่น แช่ให้ท่วม รอให้ค่าดิบนิ่ง 1-2 นาที แล้วกดบันทึก ทำ 2 จุด (เช่น 6.86 และ 4.01) แล้วกดคำนวณ</small></p>"
    "<label>น้ำยาจุดที่ 1 (pH)</label><input id=p1 type=number step=0.01 value=6.86>"
    "<button style='background:#07a' onclick='cap(1)'>บันทึกค่าดิบจุดที่ 1</button> ค่าดิบ: <b id=c1>-</b>"
    "<label>น้ำยาจุดที่ 2 (pH)</label><input id=p2 type=number step=0.01 value=4.01>"
    "<button style='background:#07a' onclick='cap(2)'>บันทึกค่าดิบจุดที่ 2</button> ค่าดิบ: <b id=c2>-</b>"
    "<button style='background:#0a7' onclick='phsave()'>คำนวณและบันทึก</button>"
    "<button style='background:#888' onclick='phreset()'>คืนค่าโรงงาน (ค่าดิบ / 100)</button>"
    "<div id=phm></div></fieldset>"
    "<fieldset><legend>ตัวคูณ N-P-K</legend><small>ค่าที่แสดง = ค่าดิบ x ตัวคูณ (1 = ค่าโรงงาน)</small><div id=npr></div>"
    "<label>N</label><input id=kn type=number step=0.001 value=" + String(npkK[0], 3) + ">"
    "<label>P</label><input id=kp type=number step=0.001 value=" + String(npkK[1], 3) + ">"
    "<label>K</label><input id=kk type=number step=0.001 value=" + String(npkK[2], 3) + ">"
    "<button style='background:#0a7' onclick=\"fetch('/npk/cal?n='+kn.value+'&p='+kp.value+'&k='+kk.value,{method:'POST'}).then(r=>r.text()).then(t=>npm.innerHTML=t)\">บันทึกตัวคูณ</button><div id=npm></div></fieldset>"
    "<script>var R={1:null,2:null},cur=null;"
    "function phl(){fetch('/ph.json').then(r=>r.json()).then(d=>{cur=d.raw;"
    "document.getElementById('phr').textContent=d.raw<0?'ยังไม่มีค่า':d.raw;"
    "document.getElementById('phv').textContent=d.raw<0?'-':d.ph.toFixed(2);"
    "if(d.npk)document.getElementById('npr').textContent='ค่าดิบ N '+d.npk[0]+' P '+d.npk[1]+' K '+d.npk[2];"
    "document.getElementById('phf').textContent='สูตร pH = '+d.a.toFixed(5)+' x ค่าดิบ + '+d.b.toFixed(3);}).catch(()=>{})}"
    "function cap(n){if(cur==null||cur<0)return alert('ยังไม่มีค่าดิบ');R[n]=cur;document.getElementById('c'+n).textContent=cur}"
    "function phpost(q){fetch('/ph/cal?'+q,{method:'POST'}).then(r=>r.text()).then(t=>{document.getElementById('phm').innerHTML=t;phl()})}"
    "function phsave(){var p1=document.getElementById('p1').value,p2=document.getElementById('p2').value;"
    "if(R[1]==null)return alert('บันทึกจุดที่ 1 ก่อน');"
    "phpost('p1='+p1+'&r1='+R[1]+(R[2]!=null?'&p2='+p2+'&r2='+R[2]:''))}"
    "function phreset(){if(confirm('คืนค่าโรงงาน?'))phpost('reset=1')}"
    "phl();setInterval(phl,2000)</script>");
}

void handlePhJson() {
  phPollMs = millis();
  wifiKeepAlive();   // ระหว่างสอบเทียบ: ไม่ปิด WiFi (ประหยัดพลังงาน)
  server.send(200, "application/json", "{\"raw\":" + String(phRaw) + ",\"ph\":" + String(phA * phRaw + phB, 3) +
              ",\"a\":" + String(phA, 6) + ",\"b\":" + String(phB, 4) +
              ",\"npk\":[" + npkRaw[0] + "," + npkRaw[1] + "," + npkRaw[2] + "],\"npkK\":[" + String(npkK[0], 4) + "," + String(npkK[1], 4) + "," + String(npkK[2], 4) + "]}");
}

void handlePhCal() {
  float a = phA, b = phB;
  if (server.hasArg("reset")) { a = 0.01f; b = 0.0f; }
  else {
    float p1 = server.arg("p1").toFloat(), r1 = server.arg("r1").toFloat();
    if (!server.hasArg("p1") || !server.hasArg("r1") || p1 <= 0 || p1 > 14) { server.send(400, "text/plain; charset=utf-8", "ค่าไม่ถูกต้อง"); return; }
    if (server.hasArg("p2") && server.hasArg("r2")) {   // 2 จุด: หาทั้งความชัน (a) และค่าชดเชย (b)
      float p2 = server.arg("p2").toFloat(), r2 = server.arg("r2").toFloat();
      if (r1 == r2 || p1 == p2) { server.send(400, "text/plain; charset=utf-8", "ค่าดิบ 2 จุดต้องต่างกัน"); return; }
      a = (p1 - p2) / (r1 - r2);
      if (a <= 0) { server.send(400, "text/plain; charset=utf-8", "ความชันติดลบ: ตรวจว่าบันทึกจุดสลับกันหรือค่ายังไม่นิ่ง"); return; }
    }
    b = p1 - a * r1;   // 1 จุด: ปรับเฉพาะค่าชดเชย (b)
  }
  phA = a; phB = b;
  prefs.begin("wifi", false);
  prefs.putFloat("phA", a); prefs.putFloat("phB", b);
  prefs.end();
  if (phRaw >= 0) soilVal[3] = phA * phRaw + phB;
  Serial.printf("pH cal: a=%.6f b=%.4f\n", a, b);
  server.send(200, "text/plain; charset=utf-8", "<b style='color:#0a7'>บันทึกแล้ว</b> pH = " + String(a, 5) + " x ค่าดิบ + " + String(b, 3));
}

void handleNpkCal() {
  const char* key[3] = {"kN", "kP", "kK"};
  const char* arg[3] = {"n", "p", "k"};
  float v[3];
  for (int i = 0; i < 3; i++) {
    v[i] = server.hasArg(arg[i]) ? server.arg(arg[i]).toFloat() : npkK[i];
    if (v[i] <= 0 || v[i] > 100) { server.send(400, "text/plain; charset=utf-8", "ตัวคูณต้องอยู่ระหว่าง 0-100"); return; }
  }
  prefs.begin("wifi", false);
  for (int i = 0; i < 3; i++) { npkK[i] = v[i]; prefs.putFloat(key[i], v[i]); soilVal[4 + i] = round(v[i] * npkRaw[i]); }
  prefs.end();
  server.send(200, "text/plain; charset=utf-8", "<b style='color:#0a7'>บันทึกแล้ว</b> N x" + String(v[0], 3) + " P x" + String(v[1], 3) + " K x" + String(v[2], 3));
}

void handleStatus() {
  String page =
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'><title>Smart-PCAT</title><style>"
    "body{font-family:sans-serif;max-width:480px;margin:20px auto;padding:0 16px}"
    "fieldset{border:1px solid #ccc;border-radius:8px;padding:8px 12px;margin:12px 0}"
    "legend{font-weight:bold;padding:0 6px}"
    "input,button{width:100%;padding:10px;margin:4px 0;box-sizing:border-box;font-size:16px}"
    "button{color:#fff;border:0;border-radius:6px}button:disabled{opacity:.5}</style></head><body>"
    "<h2>Smart-PCAT " + htmlEscape(cfg.devId) + (cfg.devId != macId() ? " [" + macId() + "]" : String("")) + " (" + (LORA_MASTER ? "Master" : "Slave") + ")</h2>"
    "<p>รหัสเครื่อง (MAC ID): <b>" + macId() + "</b><br>IP: " + WiFi.localIP().toString() + "<br>WiFi RSSI: " + WiFi.RSSI() + " dBm<br>MQTT: " +
    (mqtt.connected() ? "เชื่อมต่อแล้ว" : "ไม่ได้เชื่อมต่อ") + " (" + htmlEscape(cfg.mqttHost) + ")" +
    (LORA_MASTER ? "<br>ส่งต่อข้อมูล Slave ไป MQTT: สำเร็จ " + String(mqttFwdOk) + " / ล้มเหลว " + String(mqttFwdFail) +
                   (mqttFwdLast.length() ? " | ล่าสุด " + htmlEscape(mqttFwdLast) : String("")) : String("")) + "<br>รีเซ็ตล่าสุด: " + resetReasonStr() +
    "<br>ทำงานมา: " + (millis() / 1000) + " วินาที<br>Watchdog: " + (WDT_ENABLE ? "เปิด" : "ปิด") +
    " | กด SW1 ส่ง DONE แล้ว " + wdtManualCount + " ครั้ง</p>" + valveSection() + phSection() + loraSection() + otaForm() +
    "</body></html>";
  server.send(200, "text/html; charset=utf-8", page);
}

void otaBegin() {
  String host = "Smart-PCAT-" + cfg.devId;
  ArduinoOTA.setHostname(host.c_str());
  ArduinoOTA.onStart([]() { Serial.println("OTA start"); });
  ArduinoOTA.onEnd([]() { Serial.println("OTA done"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) { digitalWrite(LED_PIN, (p / 4096) % 2); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error %u\n", e); });
  ArduinoOTA.begin();
  server.on("/", handleStatus);
  server.on("/lora.json", handleLoraJson);
  server.on("/scan", HTTP_POST, handleScan);
  server.on("/cmd", HTTP_POST, handleCmd);
  server.on("/rs485/uid", HTTP_POST, handleSetUid);
  server.on("/rs485/probe", handleProbe);
  server.on("/rs485/scan", handleRsScan);
  server.on("/valve.json", handleValveJson);
  server.on("/valve", HTTP_POST, handleValve);
  server.on("/ph.json", handlePhJson);
  server.on("/ph/cal", HTTP_POST, handlePhCal);
  server.on("/npk/cal", HTTP_POST, handleNpkCal);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.begin();
  otaStarted = true;
  Serial.printf("OTA ready: http://%s/  (Arduino IDE: %s)\n", WiFi.localIP().toString().c_str(), host.c_str());
}

// ---------- หน้าเว็บตั้งค่า ----------
void blinkLed(unsigned long interval) {
  if (millis() - lastBlink >= interval) {
    lastBlink = millis();
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }
}

String htmlEscape(const String& s) {
  String o;
  for (char c : s) {
    if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '"') o += "&quot;";
    else if (c == '\'') o += "&#39;";
    else if (c == '&') o += "&amp;";
    else o += c;
  }
  return o;
}

String inputRow(const char* label, const char* name, const String& val,
                const char* type = "text", const char* extra = "") {
  return String("<label>") + label + "</label><input name='" + name + "' type='" + type +
         "' value='" + htmlEscape(val) + "' " + extra + ">";
}

String selectRow(const char* label, const char* name, const int* vals,
                 const char* const* texts, int n, int cur) {
  String o = String("<label>") + label + "</label><select name='" + name + "'>";
  for (int i = 0; i < n; i++)
    o += "<option value='" + String(vals[i]) + "'" + (vals[i] == cur ? " selected" : "") + ">" +
         texts[i] + "</option>";
  return o + "</select>";
}

void handleRoot() {
  int n = WiFi.scanNetworks();
  String opts;
  for (int i = 0; i < n; i++) {
    String s = htmlEscape(WiFi.SSID(i));
    opts += "<option value=\"" + s + "\">" + s + " (" + WiFi.RSSI(i) + " dBm)</option>";
  }

  String chOpts;
  for (int c = 0; c <= 40; c++)
    chOpts += "<option value='" + String(c) + "'" + (c == cfg.loraCh ? " selected" : "") +
              ">CH " + c + " - " + (2402 + 2 * c) + " MHz</option>";


  String keep = "(เว้นว่าง = ใช้รหัสเดิม)";

  String page =
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Smart-PCAT Setup</title><style>"
    "body{font-family:sans-serif;max-width:420px;margin:20px auto;padding:0 16px;color:#222}"
    "fieldset{border:1px solid #ccc;border-radius:8px;margin:12px 0;padding:8px 12px}"
    "legend{font-weight:bold;padding:0 6px}"
    "label{display:block;margin-top:6px;font-size:14px;color:#555}"
    "input,select,button{width:100%;padding:10px;margin:4px 0;box-sizing:border-box;font-size:16px}"
    "button{background:#0a7;color:#fff;border:0;border-radius:6px;margin-top:12px}"
    "small{color:#888}</style></head><body>"
    "<h2>Smart-PCAT ตั้งค่า</h2><small>MAC ID: " + macId() + " | LoRa: " +
    (loraOk ? "OK" : "ไม่พบโมดูล") + "</small>"
    "<form method='POST' action='/save'>";

  page += "<fieldset><legend>เครื่อง</legend>";
  page += inputRow("ชื่อ/รหัสเครื่อง", "devId", cfg.devId, "text", "maxlength='24' required");
  page += "</fieldset>";

  page += "<fieldset><legend>WiFi</legend>"
          "<label>เลือกเครือข่าย</label>"
          "<select onchange=\"document.getElementById('s').value=this.value\">"
          "<option value=''>-- เลือก --</option>" + opts + "</select>"
          "<label>SSID</label><input id='s' name='ssid' value='" + htmlEscape(cfg.ssid) + "' required>"
          "<label>Password</label><input name='pass' type='password' placeholder='" +
          (cfg.pass.length() ? keep : String("")) + "'></fieldset>";

  page += "<fieldset><legend>Server / MQTT</legend>";
  page += inputRow("Host (เว้นว่าง = ไม่ใช้ MQTT)", "mHost", cfg.mqttHost, "text", "placeholder='เช่น 192.168.1.10'");
  page += inputRow("Port", "mPort", String(cfg.mqttPort), "number", "min='1' max='65535'");
  page += inputRow("Username", "mUser", cfg.mqttUser);
  page += "<label>Password</label><input name='mPass' type='password' placeholder='" +
          (cfg.mqttPass.length() ? keep : String("")) + "'>";
  page += inputRow("Topic", "mTopic", cfg.mqttTopic);
  page += "</fieldset>";

  page += "<fieldset><legend>LoRa 2.4GHz (E28-2G4M20SX)</legend>"
          "";
  page += inputRow(("ID (0-" + String(LORA_MAX_ID) + ", 0 = Master)").c_str(), "lAddr", String(cfg.loraAddr), "number", ("min='0' max='" + String(LORA_MAX_ID) + "' required").c_str());
  page += "<label>CH (ช่องความถี่)</label><select name='lCh'>" + chOpts + "</select>";
  page += "</fieldset>";

  page += "<button type='submit'>บันทึกและรีสตาร์ท</button></form>";
  page += loraSection();
  page += otaForm();
  page += "</body></html>";
  server.send(200, "text/html; charset=utf-8", page);
}

void handleSave() {
  prefs.begin("wifi", false);
  prefs.putString("ssid", server.arg("ssid"));
  if (server.arg("pass").length()) prefs.putString("pass", server.arg("pass"));
  String id = server.arg("devId");
  id.trim();
  prefs.putString("devId", id.length() ? id : macId());
  String host = server.arg("mHost");
  host.trim();
  prefs.putString("mHost", host);
  prefs.putUShort("mPort", constrain(server.arg("mPort").toInt(), 1, 65535));
  prefs.putString("mUser", server.arg("mUser"));
  if (server.arg("mPass").length()) prefs.putString("mPass", server.arg("mPass"));
  prefs.putString("mTopic", server.arg("mTopic"));
  prefs.putUChar("lCh", constrain(server.arg("lCh").toInt(), 0, 40));
  prefs.putUChar("lAddr", constrain(server.arg("lAddr").toInt(), 0, LORA_MAX_ID));
  prefs.end();
  server.send(200, "text/html; charset=utf-8",
              "<meta charset='utf-8'><h2>บันทึกแล้ว กำลังรีสตาร์ท...</h2>");
  delay(1500);
  ESP.restart();
}

void startConfigPortal() {
  configMode = true;
  for (int i = 0; i < 5; i++) {  // กระพริบ 5 ครั้งเมื่อเข้าโหมดตั้งค่า
    digitalWrite(LED_PIN, HIGH); delay(200);
    digitalWrite(LED_PIN, LOW);  delay(200);
  }
  WiFi.mode(WIFI_AP_STA);
  apSsid = String("Smart-PCAT-") + cfg.devId;
  WiFi.softAP(apSsid.c_str());  // ไม่มีรหัสผ่าน
  dns.start(53, "*", WiFi.softAPIP());
  server.on("/", handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.on("/lora.json", handleLoraJson);
  server.on("/scan", HTTP_POST, handleScan);
  server.on("/cmd", HTTP_POST, handleCmd);
  server.on("/rs485/uid", HTTP_POST, handleSetUid);
  server.on("/rs485/probe", handleProbe);
  server.on("/rs485/scan", handleRsScan);
  server.onNotFound(handleRoot);  // captive portal
  server.begin();
  Serial.printf("Config mode: AP '%s' -> http://%s\n", apSsid.c_str(),
                WiFi.softAPIP().toString().c_str());
}

bool buttonHeldAtBoot() {
  // ต้องกดค้างต่อเนื่อง 1 วินาทีหลังบูต
  unsigned long t = millis();
  while (millis() - t < 1000) {
    if (digitalRead(BUTTON_PIN) == HIGH) return false;
    delay(10);
  }
  return true;
}

// ---------- WiFi เปิด/ปิด (Slave ประหยัดพลังงาน) ----------
bool loraOnly = false, wifiOn = false, wifiReturn = false;
unsigned long wifiOnMs = 0, lastWifiOk = 0;

void wifiKeepAlive() { if (wifiOn) wifiOnMs = millis(); }   // ต่อเวลาเปิด WiFi อีก 10 นาที

void wifiOffNow(const char* why) {
  if (mqtt.connected()) mqtt.disconnect();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  loraOnly = true; wifiOn = false;
  digitalWrite(LED_PIN, LOW);
  Serial.printf("WiFi OFF (%s) -> LoRa only\n", why);
}

void wifiOnStart() {
  if (!cfg.ssid.length()) { Serial.println("WiFi ON: no SSID saved"); return; }
  if (!loraOnly) { wifiOnMs = millis(); return; }   // เปิดอยู่แล้ว: ต่อเวลาอีก 10 นาที
  loraOnly = false; wifiOn = true; wifiReturn = true;
  wifiOnMs = lastWifiOk = millis();
  WiFi.mode(WIFI_STA);
  WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
  Serial.printf("WiFi ON (command) for %lu min\n", PS_WIFI_MS / 60000);
}

// Slave: ไม่ได้ยิน Master เกิน MASTER_LOST_MS -> เปิด WiFi ค้างไว้ ส่งข้อมูลขึ้น MQTT และรับคำสั่งเอง
// ได้ยิน Master อีกครั้ง (masterHeard) -> กลับไปใช้ LoRa, WiFi ปิดเองตามโหมดประหยัดพลังงาน
void wifiFallbackLoop() {
  if (LORA_MASTER || !cfg.ssid.length()) return;
  if (!wifiFallback) {
    if (millis() - lastMasterMs < MASTER_LOST_MS) return;
    wifiFallback = true;
    fallbackTryMs = 0;
    Serial.println("Master not heard for 5 min -> WiFi mode");
  }
  if (wifiOn) { wifiOnMs = millis(); return; }   // เปิดอยู่: ไม่ให้ครบเวลา 10 นาทีแล้วปิด
  if (fallbackTryMs && millis() - fallbackTryMs < WIFI_RETRY_MS) return;
  fallbackTryMs = millis();
  wifiOnStart();
}

void setup() {
  pinMode(WDT_DONE_PIN, OUTPUT);     // TPL5010 DONE: ประกาศเป็นอย่างแรก
  digitalWrite(WDT_DONE_PIN, HIGH);
#if !LORA_MASTER
  pinMode(VALVE_OPEN_PIN, OUTPUT);   // วาล์ว: เริ่มต้น LOW ทั้งคู่
  pinMode(VALVE_CLOSE_PIN, OUTPUT);
  pinMode(RELAY2_PIN, OUTPUT);
  digitalWrite(RELAY2_PIN, LOW);
  valveStop();
  valveCmd(false);   // ทุกครั้งที่รีเซ็ต/เปิดเครื่อง: สั่งปิดวาล์ว (47 LOW / 21 HIGH 5 วินาที)
#endif
  Serial.begin(115200);
  // LED ติดทันทีที่โปรแกรมเริ่ม: ถ้าเปิดไฟแล้ว LED ยังดับสนิท = ชิปค้างก่อนเข้าโปรแกรม (ปัญหาฮาร์ดแวร์/ไฟเลี้ยง)
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // รอไฟเลี้ยง (Hi-Link) นิ่งก่อนเปิด LoRa/WiFi ซึ่งดึงกระแสกระชาก — ถ้ารีเซ็ตเพราะไฟตก รอนานขึ้น
  esp_reset_reason_t rr = esp_reset_reason();
  unsigned long settle = (rr == ESP_RST_BROWNOUT) ? 3000 : 1000;
  unsigned long t0 = millis();
  while (millis() - t0 < settle) { delay(100); feedWatchdog(); }
  Serial.printf("Reset reason: %d, settle %lums\n", (int)rr, settle);
  digitalWrite(LED_PIN, LOW);

  loadConfig();
  camLinksLoad();
  printConfig();
  loraBegin();
  dht.begin();
  inputsSetup();
  soilSetup();

  if (buttonHeldAtBoot()) {
    startConfigPortal();
    return;
  }

#if POWER_SAVE
  setCpuFrequencyMhz(80);   // ประหยัดพลังงาน: ลดความเร็ว CPU (240 -> 80 MHz)
#endif
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  mqtt.setServer(cfg.mqttHost.c_str(), cfg.mqttPort);
  mqtt.setBufferSize(4096);   // ข้อความ JSON ของ Slave / รายชื่อเครื่องลูก ยาวเกิน 256 ไบต์ (ค่าเริ่มต้น)
  mqtt.setCallback(mqttOnMessage);
#if POWER_SAVE
  wifiOffNow("power save");   // เริ่มด้วย LoRa อย่างเดียว เปิด WiFi เมื่อได้รับคำสั่ง
#else
  if (cfg.ssid.length()) {
    Serial.printf("Connecting to %s\n", cfg.ssid.c_str());
    WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
  } else
#endif
  if (!cfg.ssid.length()) {
    Serial.println("No WiFi saved. Hold GPIO6 at boot to configure.");
  }
}

// รีเซ็ตตัวเองเมื่อครบ AUTO_RESTART_MS (ไม่รีเซ็ตระหว่างอัปเดตเฟิร์มแวร์หรือวาล์วกำลังเปิด/ปิด)
void autoRestartLoop() {
  if (!AUTO_RESTART_MS || millis() < AUTO_RESTART_MS) return;
  if (Update.isRunning() || valveState == V_OPENING || valveState == V_CLOSING) return;
  Serial.println("Auto restart (24h)");
  if (mqtt.connected()) {
    mqtt.publish((cfg.mqttTopic + "/" + cfg.devId + "/event").c_str(), "auto_restart_24h");
    mqtt.loop();
  }
  delay(200);
  ESP.restart();
}

void loop() {
  autoRestartLoop();
  static unsigned long lastFeed = 0;
  if (millis() - lastFeed >= WDT_FEED_MS) { lastFeed = millis(); feedWatchdog(); }

  // กด SW1 (GPIO6) ระหว่างทำงาน = ส่งพัลส์ DONE ไป TPL5010 ด้วยมือ (ทำงานแม้ WDT_ENABLE = 0)
  static bool swPrev = HIGH;
  static unsigned long swT = 0;
  bool sw = digitalRead(BUTTON_PIN);
  if (sw != swPrev && millis() - swT > 50) {
    swT = millis();
    swPrev = sw;
    if (sw == LOW) {
      pulseDone();
      wdtManualCount++;
      Serial.printf("SW1: manual DONE pulse #%lu\n", wdtManualCount);
      bool led = digitalRead(LED_PIN);
      digitalWrite(LED_PIN, !led); delay(60); digitalWrite(LED_PIN, led);
    }
  }

  if (configMode) {
    dns.processNextRequest();
    server.handleClient();
    sensorLoop();
    inputLoop();
    soilLoop();
    camLoop();
    valveLoop();
    loraHandleRx();   // รับ LoRa / สแกนได้ในโหมดตั้งค่าด้วย
    blinkLed(500);
    return;
  }

  server.handleClient();   // หน้าสถานะ + OTA ผ่านเว็บ
  if (otaStarted) ArduinoOTA.handle();

  // LoRa: Master = รับแล้วส่งต่อ MQTT / Slave = ส่ง hello ครั้งเดียวหลังบูต + ตอบ PING (ทำงานแม้ไม่มี WiFi)
  sensorLoop();
  inputLoop();
  soilLoop();
  camLoop();
  camLinkLoop();
  valveLoop();
  loraHandleRx();
  // Slave: ส่ง hello ครั้งเดียวหลังบูต (ประกาศตัวกับ Master)
  // Master: ส่ง PING ถามทุกเครื่องครั้งเดียวหลังบูต
  static bool bootScanDone = false;
  if (loraOk && LORA_MASTER && !bootScanDone && millis() > 3000) {
    bootScanDone = true;
    Serial.println("Boot scan: PING all IDs");
    loraScan();
  }
  // Master: ถามข้อมูลเครื่องลูกทุก 1 นาที (ไม่ล้างรายชื่อ) -> PONG ถูกส่งต่อไป MQTT <รหัส Slave>/data
  static uint32_t lastPoll = 0;
  if (loraOk && LORA_MASTER && bootScanDone && millis() - lastPoll >= DATA_SEND_MS &&
      !(scanStartMs && millis() - scanStartMs < SCAN_WINDOW_MS)) {
    if (lastPoll) { Serial.println("Poll: PING all IDs"); loraSend("PING"); }
    lastPoll = millis();
  }

  static bool helloSent = false;
  if (loraOk && !LORA_MASTER && !helloSent && millis() > 2000) {
    helloSent = true;
    loraSend("hello " + String(++loraTxCount));
  }

  // Slave: คำสั่งเปิด/ปิด WiFi, ครบเวลา 10 นาทีปิดเอง (ไม่ปิดระหว่างอัปเดตเฟิร์มแวร์)
  if (!LORA_MASTER) {
    wifiFallbackLoop();
    if (wifiReq == 1) { wifiReq = 0; wifiOnStart(); }
    else if (wifiReq == -1) { wifiReq = 0; if (!loraOnly) wifiOffNow("command"); }
    if (POWER_SAVE && wifiOn && !Update.isRunning() && millis() - wifiOnMs > PS_WIFI_MS) wifiOffNow("10 min window end");
  }
  // Slave: ต่อ WiFi ไม่ได้ / ประหยัดพลังงาน -> ปิด WiFi รอรับคำสั่งจาก LoRa อย่างเดียว
  if (loraOnly) {
    static unsigned long lb = 0;   // LED: กระพริบสั้นทุก 3 วินาที = โหมด LoRa อย่างเดียว
    if (millis() - lb >= 3000) { lb = millis(); digitalWrite(LED_PIN, HIGH); delay(POWER_SAVE ? 15 : 50); digitalWrite(LED_PIN, LOW); }
    if (POWER_SAVE) delay(5);   // ให้ CPU ได้พัก (idle) ระหว่างรอบ
    return;
  }
  if (WiFi.status() == WL_CONNECTED) lastWifiOk = millis();
  if (!LORA_MASTER && WiFi.status() != WL_CONNECTED &&
      (!cfg.ssid.length() || millis() - lastWifiOk > WIFI_TIMEOUT_MS)) {
    wifiOffNow("not available");
    return;
  }

  static unsigned long lastRetry = 0;
  if (WiFi.status() == WL_CONNECTED) {
    static bool printed = false;
    if (!printed) {
      Serial.printf("Connected, IP: %s\n", WiFi.localIP().toString().c_str());
      printed = true;
      wifiReturn = false;
      otaBegin();
      for (int i = 0; i < 3; i++) {  // กระพริบ 3 ครั้งเมื่อเชื่อมต่อได้
        digitalWrite(LED_PIN, HIGH); delay(200);
        digitalWrite(LED_PIN, LOW);  delay(200);
      }
    }
    if (wifiReturn) {   // เปิด WiFi กลับมาอีกครั้ง: เริ่มเว็บเซิร์ฟเวอร์ใหม่
      wifiReturn = false;
      server.stop(); server.begin();
      Serial.printf("WiFi back, IP: %s\n", WiFi.localIP().toString().c_str());
    }
    digitalWrite(LED_PIN, LOW);
    mqttLoop();
  } else {
    blinkLed(100);  // กระพริบถี่
    if (cfg.ssid.length() && millis() - lastRetry > 15000) {
      lastRetry = millis();
      WiFi.disconnect();
      WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
    }
  }
}
