// ตรวจว่ามีสัญญาณ UART (PMS7003 TX) วิ่งเข้าขาไหนบ้าง: นับการเปลี่ยนระดับลอจิกในแต่ละขา 1 วินาที
const int PINS[] = {38, 39, 40, 41, 42, 37, 36, 35, 21, 47, 14, 10, 9};
const int N = sizeof(PINS) / sizeof(PINS[0]);

void setup() {
  pinMode(12, OUTPUT); digitalWrite(12, HIGH);
  Serial.begin(115200);
  for (int i = 0; i < N; i++) pinMode(PINS[i], INPUT);
}

void loop() {
  uint32_t cnt[N] = {0};
  int last[N];
  for (int i = 0; i < N; i++) last[i] = digitalRead(PINS[i]);
  uint32_t t = millis();
  while (millis() - t < 1000) {
    for (int i = 0; i < N; i++) {
      int v = digitalRead(PINS[i]);
      if (v != last[i]) { cnt[i]++; last[i] = v; }
    }
  }
  digitalWrite(12, LOW); delayMicroseconds(10); digitalWrite(12, HIGH);
  Serial.print("edges/s:");
  for (int i = 0; i < N; i++) Serial.printf(" G%d=%lu(%d)", PINS[i], cnt[i], last[i]);
  Serial.println();
}
