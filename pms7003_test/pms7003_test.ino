// ทดสอบอ่านฝุ่น PMS7003 (Smart-PCAT V.3.1.0, ESP32-S3)
// ต่อสาย: ขา TX21 บนบอร์ด = สายจาก PMS TX (ESP รับที่ GPIO21), ขา RX47 = ไป PMS RX (ESP ส่งที่ GPIO47), 9600 8N1
// ดูผลที่ Serial Monitor 115200
// - LED13 ติด 0.2 วินาทีเมื่อได้เฟรมที่ checksum ถูกต้อง

#define PMS_TX       47
#define PMS_RX       21
#define LED_PIN      13
#define WDT_DONE_PIN 12   // TPL5010: ต้องส่งพัลส์ ไม่อย่างนั้นบอร์ดรีเซ็ตทุก ~1 นาที

HardwareSerial PMS(1);

void feedWatchdog() {
  digitalWrite(WDT_DONE_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(WDT_DONE_PIN, HIGH);
}

// อ่านเฟรม 32 ไบต์: 0x42 0x4D len(28) data[13 x uint16] checksum
bool readFrame(uint16_t v[13]) {
  static uint8_t buf[32];
  static int idx = 0;
  while (PMS.available()) {
    uint8_t b = PMS.read();
    if (idx == 0 && b != 0x42) continue;
    if (idx == 1 && b != 0x4D) { idx = 0; continue; }
    buf[idx++] = b;
    if (idx < 32) continue;
    idx = 0;
    uint16_t sum = 0;
    for (int i = 0; i < 30; i++) sum += buf[i];
    uint16_t chk = (buf[30] << 8) | buf[31];
    if (sum != chk) { Serial.println("checksum ผิด"); return false; }
    for (int i = 0; i < 13; i++) v[i] = (buf[4 + i * 2] << 8) | buf[5 + i * 2];
    return true;
  }
  return false;
}

void setup() {
  pinMode(WDT_DONE_PIN, OUTPUT);
  digitalWrite(WDT_DONE_PIN, HIGH);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  delay(1000);
  Serial.println("PMS7003 test: ESP RX=21 TX=47 @9600");
  PMS.begin(9600, SERIAL_8N1, PMS_RX, PMS_TX);
}

uint32_t lastFeed = 0, lastFrame = 0, ledOff = 0;

void loop() {
  if (millis() - lastFeed > 1000) { feedWatchdog(); lastFeed = millis(); }
  if (ledOff && millis() > ledOff) { digitalWrite(LED_PIN, LOW); ledOff = 0; }

  uint16_t v[13];
  if (readFrame(v)) {
    lastFrame = millis();
    digitalWrite(LED_PIN, HIGH); ledOff = millis() + 200;
    Serial.printf("PM1.0=%u  PM2.5=%u  PM10=%u ug/m3 (ATM) | CF1: %u/%u/%u\n",
                  v[3], v[4], v[5], v[0], v[1], v[2]);
    Serial.printf("  อนุภาค/0.1L  >0.3:%u >0.5:%u >1.0:%u >2.5:%u >5.0:%u >10:%u\n",
                  v[6], v[7], v[8], v[9], v[10], v[11]);
  }
  if (millis() - lastFrame > 5000) {
    Serial.println("ไม่มีข้อมูลจาก PMS7003 (เช็คสาย/ไฟ 5V/สลับ TX-RX)");
    lastFrame = millis();
  }
}
