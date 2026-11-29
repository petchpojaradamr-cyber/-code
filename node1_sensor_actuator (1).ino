/*
  ESP32 #1  -  Sensor + Actuator Node  (Smart Tidal Flood Barrier)
  ------------------------------------------------------------------
  หน้าที่:
    1) อ่าน HC-SR04 x2 (ฝั่ง A = ทะเล, ฝั่ง B = เมือง) และ Rain Sensor
    2) ส่งค่าไปหา ESP32 #2 ทาง ESP-NOW (ไร้สาย)
    3) รับคำสั่งจาก ESP32 #2 แล้วขับ Servo (บานประตู) และปั๊ม
    4) Failsafe: ถ้าไม่ได้รับคำสั่งเกิน 2 วินาที -> ปิดบาน 90 องศา, ปิดปั๊ม
  5) ทดสอบด้วยมือผ่าน Serial Monitor (115200, ส่ง Newline) พิมพ์ help ดูคำสั่ง

  ไลบรารี: ESP32Servo (Library Manager)   บอร์ด: ESP32 Dev Module
  *** แก้ค่าในส่วน "CONFIG" ให้ตรงกับ PCB และถังจริงก่อนใช้งาน ***
*/
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <ESP32Servo.h>

// ===================== CONFIG =====================
// --- ขา (ตั้งตามที่ต่อจริง ตรวจกับ PCB ด้วยมัลติมิเตอร์) ---
const uint8_t PIN_TRIG_A = 18;   // HC-SR04 #1 (ฝั่ง A)
const uint8_t PIN_ECHO_A = 19;   // ต้องผ่านวงจรลดแรงดัน 1k/2k
const uint8_t PIN_TRIG_B = 21;   // HC-SR04 #2 (ฝั่ง B)
const uint8_t PIN_ECHO_B = 22;   // ต้องผ่านวงจรลดแรงดัน 1k/2k
const uint8_t PIN_RAIN   = 34;   // Rain AO ต้องเป็นขา ADC1 (32-39) เท่านั้น
const uint8_t PIN_SERVO  = 23;
const uint8_t PIN_PUMP   = 5;    // ขาที่ไปรีเลย์/โมดูล MOSFET (GPIO5 เป็น Strapping pin: ตอนบูตจะเป็น HIGH ชั่วครู่)

// LED แสดงสถานะ (ใส่ -1 ถ้าไม่ใช้)
const int8_t PIN_LED_GREEN  = -1;   // OPEN
const int8_t PIN_LED_YELLOW = -1;   // PREPARE
const int8_t PIN_LED_RED    = -1;   // CLOSED / FLOOD / LINK_LOST
const int8_t PIN_LED_BLUE   = -1;   // RELEASE

// --- ปั๊ม ---
#define PUMP_USE_PWM    0   // 0 = รีเลย์ เปิด/ปิด,  1 = โมดูล MOSFET ปรับความเร็ว PWM
#define PUMP_ACTIVE_LOW 1   // โมดูลรีเลย์ส่วนใหญ่ทำงานเมื่อสัญญาณเป็น LOW (ใช้เฉพาะโหมดรีเลย์)

// --- Servo: มุมจริงของ Servo ที่ทำให้บาน "จม" และ "ตั้งตรง" (ต้อง Calibrate) ---
const int SERVO_AT_OPEN   = 40;   // บานจม/นอนราบ  (gate = 0)
const int SERVO_AT_CLOSED = 130;  // บานตั้งตรง    (gate = 90)

// --- ถัง: ระยะจากหน้าเซนเซอร์ถึงพื้นถัง (วัดตอนถังว่าง) ---
const float BASE_A_CM = 30.0f;
const float BASE_B_CM = 30.0f;

// --- เวลา ---
const uint32_t READ_MS     = 120;    // อ่านเซนเซอร์ทุก 120 ms
const uint32_t SEND_MS     = 250;    // ส่งข้อมูลทุก 250 ms
const uint32_t FAILSAFE_MS = 2000;   // ไม่ได้รับคำสั่งเกินนี้ -> Failsafe
// ==================================================

// ---------- โครงสร้าง Packet (ต้องเหมือนกันทั้งสองบอร์ด) ----------
const uint8_t MAGIC = 0xA5;
enum : uint8_t { TYPE_SENSOR = 1, TYPE_CMD = 2 };
enum : uint8_t { ST_OPEN = 0, ST_PREPARE, ST_CLOSED, ST_FLOOD, ST_RELEASE, ST_LINK_LOST };

struct __attribute__((packed)) SensorPacket {
  uint8_t  magic, type;
  uint16_t seq;
  float    hA, hB;        // ระดับน้ำ cm
  uint16_t rainAdc;       // 0-4095 (ยิ่งเปียกค่ายิ่งต่ำ)
  uint8_t  flags;         // bit0 = เซนเซอร์ A อ่านไม่ได้, bit1 = B อ่านไม่ได้
  uint32_t ms;
};
struct __attribute__((packed)) CommandPacket {
  uint8_t  magic, type;
  uint16_t seq;
  uint8_t  state;         // ST_*
  uint8_t  gate;          // 0-90 องศา
  uint8_t  pump;          // 0-100 %
};

// ---------- จับคู่ด้วย MAC ----------
// ใส่ MAC ของ "บอร์ดอีกตัว" ตรงนี้ (ดูได้จาก Serial Monitor: พิมพ์ mac หรือดูบรรทัด "MAC (copy)" ตอนบูต)
// ถ้าปล่อยเป็น FF:FF:FF:FF:FF:FF = ไม่จับคู่ (broadcast) ใช้งานได้เหมือนเดิม
uint8_t PEER_MAC[6] = {0x20, 0x9B, 0xA9, 0x93, 0xB7, 0x0C};   // MAC ของ Node2 (20:9b:a9:93:b7:0c)
const char *NODE_NAME = "Node1";

// ---------- ตัวแปร ----------
Servo gateServo;
#if PUMP_USE_PWM
ESP32PWM pumpPwm;
#endif

struct Filter {                 // Median ของค่าล่าสุด (กัน Noise)
  float buf[5]; uint8_t n = 0, idx = 0; float lastGood = NAN;
  void push(float v) {
    if (!isnan(v)) lastGood = v;
    if (isnan(lastGood)) return;
    buf[idx] = lastGood; idx = (idx + 1) % 5; if (n < 5) n++;
  }
  float get() {
    if (n == 0) return NAN;
    float t[5]; memcpy(t, buf, n * sizeof(float));
    for (uint8_t i = 1; i < n; i++) { float k = t[i]; int j = i - 1; while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; j--; } t[j + 1] = k; }
    return t[n / 2];
  }
};
Filter fA, fB;
uint8_t sensorFlags = 0;
float hA = 0, hB = 0;
uint16_t rainAdc = 4095;
uint16_t txSeq = 0;

volatile bool newCmd = false;
CommandPacket rxCmd;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
bool linkSeen = false;
uint32_t lastCmdMs = 0;
uint8_t curState = ST_OPEN, curGate = 0, curPump = 0;
uint32_t tRead = 0, tSend = 0, tLog = 0;

// ---------- ESP-NOW รับคำสั่ง ----------
bool isPaired() { for (int i = 0; i < 6; i++) if (PEER_MAC[i] != 0xFF) return true; return false; }

void printMac() {
  uint8_t m[6]; WiFi.macAddress(m);
  Serial.printf("# %s MAC (copy): {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}\n", NODE_NAME, m[0], m[1], m[2], m[3], m[4], m[5]);
  Serial.printf("# จับคู่กับ: %s\n", isPaired() ? "PEER_MAC (unicast, กรองเฉพาะบอร์ดนั้น)" : "ไม่ได้ตั้ง (broadcast)");
}

void handleRecv(const uint8_t *src, const uint8_t *data, int len) {
  if (isPaired() && memcmp(src, PEER_MAC, 6) != 0) return;   // รับเฉพาะบอร์ดที่จับคู่
  if (len != sizeof(CommandPacket)) return;
  CommandPacket p; memcpy(&p, data, sizeof(p));
  if (p.magic != MAGIC || p.type != TYPE_CMD) return;
  portENTER_CRITICAL(&mux); rxCmd = p; newCmd = true; portEXIT_CRITICAL(&mux);
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handleRecv(info->src_addr, data, len); }
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handleRecv(mac, data, len); }
#endif

// ---------- เซนเซอร์ ----------
float readDistanceCm(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 30000UL);   // timeout 30 ms
  if (us == 0) return NAN;
  float d = us * 0.0343f / 2.0f;
  if (d < 2.0f || d > 400.0f) return NAN;
  return d;
}

float levelFrom(float distCm, float baseCm) {
  float h = baseCm - distCm;
  return h < 0 ? 0 : h;
}

void readSensors() {
  float dA = readDistanceCm(PIN_TRIG_A, PIN_ECHO_A);
  delay(30);                                          // กันเสียงสะท้อนชนกัน
  float dB = readDistanceCm(PIN_TRIG_B, PIN_ECHO_B);
  sensorFlags = (isnan(dA) ? 1 : 0) | (isnan(dB) ? 2 : 0);
  fA.push(dA); fB.push(dB);
  float mA = fA.get(), mB = fB.get();
  if (!isnan(mA)) hA = levelFrom(mA, BASE_A_CM);
  if (!isnan(mB)) hB = levelFrom(mB, BASE_B_CM);

  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_RAIN);
  rainAdc = sum / 8;
}

void sendSensors() {
  SensorPacket p;
  p.magic = MAGIC; p.type = TYPE_SENSOR; p.seq = txSeq++;
  p.hA = hA; p.hB = hB; p.rainAdc = rainAdc; p.flags = sensorFlags; p.ms = millis();
  esp_now_send(PEER_MAC, (uint8_t *)&p, sizeof(p));
}

// ---------- Actuator ----------
void setGate(uint8_t deg) {
  deg = constrain(deg, 0, 90);
  curGate = deg;
  int angle = map(deg, 0, 90, SERVO_AT_OPEN, SERVO_AT_CLOSED);
  gateServo.write(angle);
}

void setPump(uint8_t pct) {
  pct = constrain(pct, 0, 100);
  curPump = pct;
#if PUMP_USE_PWM
  pumpPwm.write((uint32_t)pct * 1023 / 100);          // 10-bit
#else
  bool on = pct > 0;
  digitalWrite(PIN_PUMP, (on != (bool)PUMP_ACTIVE_LOW) ? HIGH : LOW);
#endif
}

void ledWrite(int8_t pin, bool on) { if (pin >= 0) digitalWrite(pin, on ? HIGH : LOW); }

void updateLeds(uint32_t now) {
  bool blink = (now / 300) % 2;
  ledWrite(PIN_LED_GREEN,  curState == ST_OPEN);
  ledWrite(PIN_LED_YELLOW, curState == ST_PREPARE);
  ledWrite(PIN_LED_BLUE,   curState == ST_RELEASE);
  bool red = (curState == ST_CLOSED) || ((curState == ST_FLOOD || curState == ST_LINK_LOST) && blink);
  ledWrite(PIN_LED_RED, red);
}

// ---------- ทดสอบด้วยมือ (Serial Monitor 115200, ส่ง Newline) ----------
bool manual = false;
char lineBuf[40];
uint8_t lineLen = 0;

void printHelp() {
  Serial.println("# ===== คำสั่งทดสอบ Node1 =====");
  Serial.println("#  gate N   สั่งบาน 0-90 องศา        pump N   สั่งปั๊ม 0-100 (รีเลย์: >0 = เปิด)");
  Serial.println("#  sweep    กวาดบาน 0->90->0          led N    ทดสอบไฟ State 0-5 (0 OPEN,1 PREPARE,2 CLOSED,3 FLOOD,4 RELEASE,5 LINK_LOST)");
  Serial.println("#  read     อ่านเซนเซอร์ 1 ครั้ง       auto     กลับโหมดปกติ (รับคำสั่งจาก Node2)");
  Serial.println("#  mac      แสดง MAC ของบอร์ดนี้ (ไว้ใส่ PEER_MAC ของอีกบอร์ด)");
  Serial.println("#  คำสั่ง gate/pump/led/sweep จะเข้าโหมดมือ (ไม่รับคำสั่งไร้สาย) จนกว่าจะพิมพ์ auto");
}

void handleSerialLine(char *s) {
  for (char *q = s; *q; q++) *q = tolower(*q);
  int n = 0;
  if (!*s) return;
  if (!strcmp(s, "help") || !strcmp(s, "?")) printHelp();
  else if (!strcmp(s, "mac")) printMac();
  else if (!strcmp(s, "auto")) { manual = false; Serial.println("# manual OFF -> โหมดปกติ"); }
  else if (!strcmp(s, "read")) {
    for (int i = 0; i < 5; i++) { readSensors(); delay(40); }
    Serial.printf("# read: hA=%.1f hB=%.1f rain=%u flags=%u (bit0=A อ่านไม่ได้, bit1=B อ่านไม่ได้)\n", hA, hB, rainAdc, sensorFlags);
  }
  else if (sscanf(s, "gate %d", &n) == 1) {
    manual = true; setGate((uint8_t)constrain(n, 0, 90));
    Serial.printf("# manual: gate=%u deg (servo=%d)\n", curGate, (int)map(curGate, 0, 90, SERVO_AT_OPEN, SERVO_AT_CLOSED));
  }
  else if (sscanf(s, "pump %d", &n) == 1) {
    manual = true; setPump((uint8_t)constrain(n, 0, 100));
    Serial.printf("# manual: pump=%u%%\n", curPump);
  }
  else if (sscanf(s, "led %d", &n) == 1) {
    manual = true; curState = (uint8_t)constrain(n, 0, 5);
    Serial.printf("# manual: led state=%u\n", curState);
  }
  else if (!strcmp(s, "sweep")) {
    manual = true; Serial.println("# sweep 0 -> 90 -> 0");
    for (int d = 0; d <= 90; d += 5) { setGate(d); delay(120); }
    for (int d = 90; d >= 0; d -= 5) { setGate(d); delay(120); }
    Serial.println("# sweep done");
  }
  else Serial.println("# ไม่รู้จักคำสั่ง พิมพ์ help");
}

void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { lineBuf[lineLen] = 0; handleSerialLine(lineBuf); lineLen = 0; }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = ch;
  }
}

void handleRadioCommand(uint32_t now) {
  if (manual) { newCmd = false; return; }   // โหมดทดสอบมือ: ไม่สนคำสั่งไร้สายและ Failsafe
  if (newCmd) {
    CommandPacket c;
    portENTER_CRITICAL(&mux); c = rxCmd; newCmd = false; portEXIT_CRITICAL(&mux);
    linkSeen = true; lastCmdMs = now;
    curState = c.state;
    setGate(c.gate);
    setPump(c.pump);
  }
  if (linkSeen && (now - lastCmdMs > FAILSAFE_MS)) {   // Failsafe
    curState = ST_LINK_LOST;
    setGate(90);
    setPump(0);
  }
}

void setup() {
  // ปิดปั๊มก่อนอย่างอื่น
#if !PUMP_USE_PWM
  digitalWrite(PIN_PUMP, PUMP_ACTIVE_LOW ? HIGH : LOW);   // ตั้งระดับ "ปิด" ก่อนเปิดขาเป็น OUTPUT กันรีเลย์กระตุก
  pinMode(PIN_PUMP, OUTPUT);
  digitalWrite(PIN_PUMP, PUMP_ACTIVE_LOW ? HIGH : LOW);
#endif
  Serial.begin(115200);
  pinMode(PIN_TRIG_A, OUTPUT); pinMode(PIN_ECHO_A, INPUT);
  pinMode(PIN_TRIG_B, OUTPUT); pinMode(PIN_ECHO_B, INPUT);
  analogReadResolution(12);
  int8_t leds[4] = {PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED, PIN_LED_BLUE};
  for (int i = 0; i < 4; i++) if (leds[i] >= 0) pinMode(leds[i], OUTPUT);

  ESP32PWM::allocateTimer(0);
#if PUMP_USE_PWM
  ESP32PWM::allocateTimer(1);
#endif
  gateServo.setPeriodHertz(50);
  gateServo.attach(PIN_SERVO, 500, 2400);
#if PUMP_USE_PWM
  pumpPwm.attachPin(PIN_PUMP, 1000, 10);
#endif
  setPump(0);
  setGate(0);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init FAILED"); while (true) delay(1000); }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer; memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, PEER_MAC, 6); peer.channel = 0; peer.encrypt = false;
  esp_now_add_peer(&peer);

  printMac();
  Serial.println("Node1 ready (gate OPEN, pump OFF)  | พิมพ์ help เพื่อดูคำสั่งทดสอบ");
}

void loop() {
  uint32_t now = millis();
  if (now - tRead >= READ_MS) { tRead = now; readSensors(); }
  if (now - tSend >= SEND_MS) { tSend = now; sendSensors(); }
  pollSerial();
  handleRadioCommand(now);
  updateLeds(now);
  if (now - tLog >= 1000) {
    tLog = now;
    Serial.printf("hA=%.1f hB=%.1f rain=%u flags=%u | state=%u gate=%u pump=%u link=%s\n",
                  hA, hB, rainAdc, sensorFlags, curState, curGate, curPump,
                  (linkSeen && curState != ST_LINK_LOST) ? "OK" : (linkSeen ? "LOST" : "waiting"));
  }
}
