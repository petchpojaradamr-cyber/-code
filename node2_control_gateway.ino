/*
  ESP32 #2  -  Control Node + PC Gateway  (Smart Tidal Flood Barrier)
  ------------------------------------------------------------------
  หน้าที่:
    1) รับค่าเซนเซอร์จาก ESP32 #1 ทาง ESP-NOW
    2) ตัดสินใจ (State Machine) แล้วส่งคำสั่ง มุมบาน + ปั๊ม กลับไปที่ ESP32 #1
    3) ส่งข้อมูลเข้า PC ทาง USB Serial ทุก 1 วินาที (ใช้กับ pc_logger.py)
    4) ถ้าไม่ได้รับข้อมูลเกิน 2 วินาที -> LINK_LOST สั่งปิดบาน
  5) โหมดทดสอบ State ผ่าน Serial Monitor (115200, ส่ง Newline) พิมพ์ help ดูคำสั่ง
     เช่น  test auto  /  test flood  /  sim 6 1 4000  /  test stop

  State: OPEN -> PREPARE -> CLOSED -> FLOOD_ALERT, RELEASE (ลดบานช้าๆ), LINK_LOST
  *** ค่าตัวเลขทั้งหมดเป็นค่าตั้งต้น ต้อง Calibrate กับโมเดลจริง ***
*/
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ===================== CONFIG =====================
// --- Rain Sensor ---
#define RAIN_ENABLED 0             // 0 = ยังไม่ได้ต่อเซนเซอร์ฝน (ไม่นำค่าฝนมาใช้)  1 = ใช้ค่าฝนเร่งบาน
                                   // (ขา ADC ที่ลอยอยู่จะอ่านได้ใกล้ 0 = "เปียกสุด" ทำให้บานยกเอง จึงต้องปิดไว้จนกว่าจะต่อจริง)
const int   RAIN_DRY_ADC = 4000;   // ค่า ADC ตอนแผ่นแห้ง (วัดจริง)   // แผ่นแห้ง
const int   RAIN_WET_ADC = 1500;   // เปียกมาก
const float RAIN_BOOST_CM = 1.0f;  // ฝนหนักสุด = เหมือน dH เพิ่ม 1 cm (Feedforward)

// --- เกณฑ์ State (หน่วย cm, eff = (H_A - H_B) + ฝน) ---
const float T_PREP    = 1.0f;      // eff >= นี้ -> PREPARE (บานเริ่มยก 20 องศา)
const float T_HYST    = 0.4f;      // กลับ OPEN เมื่อ eff < T_PREP - T_HYST
const float T_CLOSE   = 4.0f;      // eff >= นี้ -> CLOSED (บาน 90 องศา)
const float T_RELEASE = 2.5f;      // CLOSED -> RELEASE เมื่อ eff ต่ำกว่านี้ค้างครบเวลา
const uint32_t RELEASE_HOLD_MS = 5000;
const float T_FLOOD       = 7.0f;  // H_B >= นี้ -> FLOOD_ALERT
const float T_FLOOD_HYST  = 1.0f;
const float RELEASE_DEG_PER_S = 8.0f;   // ความเร็วลดบาน (องศา/วินาที)

// --- ปั๊ม (ตามระดับน้ำฝั่งเมือง H_B) ---
const float PUMP_ON_CM   = 3.0f;
const float PUMP_OFF_CM  = 2.0f;
const float PUMP_FULL_CM = 6.0f;
const int   PUMP_MIN_PCT = 40;     // ใช้เมื่อปั๊มเป็น PWM (โหมดรีเลย์ใช้แค่ เปิด/ปิด)

const uint32_t LINK_TIMEOUT_MS = 2000;
// ==================================================

const uint8_t MAGIC = 0xA5;
enum : uint8_t { TYPE_SENSOR = 1, TYPE_CMD = 2 };

struct __attribute__((packed)) SensorPacket {
  uint8_t  magic, type;
  uint16_t seq;
  float    hA, hB;
  uint16_t rainAdc;
  uint8_t  flags;
  uint32_t ms;
};
struct __attribute__((packed)) CommandPacket {
  uint8_t  magic, type;
  uint16_t seq;
  uint8_t  state;
  uint8_t  gate;
  uint8_t  pump;
};

// ======== BEGIN LOGIC (ตรรกะตัดสินใจ ไม่ผูกกับฮาร์ดแวร์) ========
enum State : uint8_t { ST_OPEN = 0, ST_PREPARE, ST_CLOSED, ST_FLOOD, ST_RELEASE, ST_LINK_LOST };
const char *STATE_NAME[] = {"OPEN", "PREPARE", "CLOSED", "FLOOD_ALERT", "RELEASE", "LINK_LOST"};

struct Ctrl {
  State    state = ST_OPEN;
  float    gate = 0;          // มุมบานที่สั่ง 0-90
  bool     pumpOn = false;
  uint8_t  pumpPct = 0;
  uint32_t holdStart = 0;
  uint32_t lastMs = 0;
  float    eff = 0;
  float    rain01 = 0;
};

float mapf(float x, float a, float b, float c, float d) { return (x - a) * (d - c) / (b - a) + c; }

// มุมบานตามความต่างระดับ (Variable Control): 20 องศา ที่ T_PREP ไปจนถึง 90 องศา ที่ T_CLOSE
float gateFromEff(float eff) {
  if (eff < T_PREP) return 0;
  return constrain(mapf(eff, T_PREP, T_CLOSE, 20, 90), 20, 90);
}

void ctrlUpdate(Ctrl &c, float hA, float hB, uint16_t rainAdc, uint32_t now) {
#if RAIN_ENABLED
  c.rain01 = constrain((float)(RAIN_DRY_ADC - (int)rainAdc) / (float)(RAIN_DRY_ADC - RAIN_WET_ADC), 0.0f, 1.0f);
#else
  c.rain01 = 0.0f;
#endif
  float eff = (hA - hB) + RAIN_BOOST_CM * c.rain01;
  c.eff = eff;
  float dt = c.lastMs ? (now - c.lastMs) / 1000.0f : 0;
  if (dt > 1.0f) dt = 1.0f;
  c.lastMs = now;

  if (c.state == ST_LINK_LOST) {            // ลิงก์กลับมา: ลดบานจาก 90 ช้าๆ
    c.state = (eff >= T_CLOSE) ? ST_CLOSED : ST_RELEASE;
    c.gate = 90; c.holdStart = 0;
  }

  switch (c.state) {
    case ST_OPEN:
      if (eff >= T_PREP) c.state = ST_PREPARE;
      break;
    case ST_PREPARE:
      if (eff >= T_CLOSE) c.state = ST_CLOSED;
      else if (eff < T_PREP - T_HYST) c.state = ST_OPEN;
      break;
    case ST_CLOSED:
      if (hB >= T_FLOOD) { c.state = ST_FLOOD; c.holdStart = 0; }
      else if (eff < T_RELEASE) {
        if (!c.holdStart) c.holdStart = now ? now : 1;
        else if (now - c.holdStart >= RELEASE_HOLD_MS) { c.state = ST_RELEASE; c.holdStart = 0; }
      } else c.holdStart = 0;
      break;
    case ST_FLOOD:
      if (hB < T_FLOOD - T_FLOOD_HYST) c.state = ST_CLOSED;
      break;
    case ST_RELEASE:
      if (eff >= T_CLOSE) c.state = ST_CLOSED;
      else if (c.gate <= gateFromEff(eff) + 0.5f) c.state = (eff >= T_PREP) ? ST_PREPARE : ST_OPEN;
      break;
    default: break;
  }

  float target = (c.state == ST_CLOSED || c.state == ST_FLOOD) ? 90.0f : gateFromEff(eff);
  if (target >= c.gate) c.gate = target;                         // ยกบาน: ทันที
  else c.gate = fmaxf(target, c.gate - RELEASE_DEG_PER_S * dt);  // ลดบาน: ช้าๆ

  if (c.state == ST_FLOOD) { c.pumpOn = true; c.pumpPct = 100; }
  else {
    if (hB >= PUMP_ON_CM) c.pumpOn = true;
    else if (hB <= PUMP_OFF_CM) c.pumpOn = false;
    c.pumpPct = c.pumpOn ? (uint8_t)constrain(mapf(hB, PUMP_OFF_CM, PUMP_FULL_CM, PUMP_MIN_PCT, 100), PUMP_MIN_PCT, 100) : 0;
  }
}

void ctrlLinkLost(Ctrl &c) {
  c.state = ST_LINK_LOST; c.gate = 90; c.pumpOn = false; c.pumpPct = 0; c.holdStart = 0;
}

// บังคับ State (ใช้ตอนทดสอบ): ตรรกะจะทำงานต่อจาก State นั้น
void ctrlForce(Ctrl &c, State s) {
  c.state = s; c.holdStart = 0;
  if (s == ST_CLOSED || s == ST_FLOOD || s == ST_RELEASE) c.gate = 90;
}

// ชุดทดสอบอัตโนมัติ: ค่าจำลองไล่ผ่านทุก State (เทียบเวลา ms, H_A, H_B, rain)
struct KF { uint32_t t; float a, b; uint16_t rain; };
const KF AUTO_KF[] = {
  {    0, 0.5f, 0.5f, (uint16_t)RAIN_DRY_ADC},
  {  4000, 0.5f, 0.5f, (uint16_t)RAIN_DRY_ADC},   // OPEN
  { 10000, 6.0f, 0.5f, (uint16_t)RAIN_DRY_ADC},   // น้ำทะเลหนุน -> PREPARE -> CLOSED
  { 14000, 9.5f, 1.0f, (uint16_t)RAIN_DRY_ADC},
  { 18000, 9.5f, 7.5f, (uint16_t)RAIN_DRY_ADC},   // ฝั่งเมืองสูง -> FLOOD_ALERT
  { 23000, 9.5f, 7.5f, (uint16_t)RAIN_DRY_ADC},
  { 27000, 9.5f, 3.0f, (uint16_t)RAIN_DRY_ADC},   // ปั๊มระบาย -> กลับ CLOSED
  { 33000, 1.0f, 2.0f, (uint16_t)RAIN_DRY_ADC},   // น้ำทะเลลด -> ค้าง 5 วินาที -> RELEASE
  { 52000, 0.5f, 0.5f, (uint16_t)RAIN_DRY_ADC},   // ลดบานช้าๆ -> OPEN
};
const int AUTO_N = sizeof(AUTO_KF) / sizeof(AUTO_KF[0]);

// คืน false เมื่อครบเวลาชุดทดสอบ
bool autoValues(uint32_t t, float &a, float &b, uint16_t &rain) {
  if (t >= AUTO_KF[AUTO_N - 1].t) { a = AUTO_KF[AUTO_N - 1].a; b = AUTO_KF[AUTO_N - 1].b; rain = AUTO_KF[AUTO_N - 1].rain; return false; }
  for (int i = 0; i < AUTO_N - 1; i++) {
    if (t >= AUTO_KF[i].t && t < AUTO_KF[i + 1].t) {
      float k = (float)(t - AUTO_KF[i].t) / (float)(AUTO_KF[i + 1].t - AUTO_KF[i].t);
      a = AUTO_KF[i].a + k * (AUTO_KF[i + 1].a - AUTO_KF[i].a);
      b = AUTO_KF[i].b + k * (AUTO_KF[i + 1].b - AUTO_KF[i].b);
      rain = (uint16_t)(AUTO_KF[i].rain + k * ((float)AUTO_KF[i + 1].rain - (float)AUTO_KF[i].rain));
      return true;
    }
  }
  return true;
}
// ======== END LOGIC ========

// ---------- จับคู่ด้วย MAC ----------
// ใส่ MAC ของ "บอร์ดอีกตัว" ตรงนี้ (ดูได้จาก Serial Monitor: พิมพ์ mac หรือดูบรรทัด "MAC (copy)" ตอนบูต)
// ถ้าปล่อยเป็น FF:FF:FF:FF:FF:FF = ไม่จับคู่ (broadcast) ใช้งานได้เหมือนเดิม
uint8_t PEER_MAC[6] = {0x20, 0x50, 0x0D, 0x32, 0xAD, 0x74};   // MAC ของ Node1 (20:50:0d:32:ad:74)
const char *NODE_NAME = "Node2";

Ctrl ctrl;
SensorPacket rxPkt;
volatile bool newData = false;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
bool everData = false;
uint32_t lastDataMs = 0, lastPrintMs = 0, lastLostCmdMs = 0, lastSimMs = 0;
uint16_t cmdSeq = 0;

// ค่าที่แสดง/บันทึกลง PC (จากเซนเซอร์จริงหรือค่าจำลอง)
float dispA = 0, dispB = 0; uint16_t dispRain = RAIN_DRY_ADC; uint8_t dispFlags = 0;

// โหมดทดสอบ
bool simActive = false, autoRun = false;
float simA = 0, simB = 0; uint16_t simRain = RAIN_DRY_ADC;
uint32_t autoStart = 0;
char lineBuf[48];
uint8_t lineLen = 0;
bool csvMode = false;   // false = อ่านง่ายใน Serial Monitor,  true = CSV (pc_logger.py สลับให้เอง)

bool isPaired() { for (int i = 0; i < 6; i++) if (PEER_MAC[i] != 0xFF) return true; return false; }

void printMac() {
  uint8_t m[6]; WiFi.macAddress(m);
  Serial.printf("# %s MAC (copy): {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}\n", NODE_NAME, m[0], m[1], m[2], m[3], m[4], m[5]);
  Serial.printf("# จับคู่กับ: %s\n", isPaired() ? "PEER_MAC (unicast, กรองเฉพาะบอร์ดนั้น)" : "ไม่ได้ตั้ง (broadcast)");
}

void handleRecv(const uint8_t *src, const uint8_t *data, int len) {
  if (isPaired() && memcmp(src, PEER_MAC, 6) != 0) return;   // รับเฉพาะบอร์ดที่จับคู่
  if (len != sizeof(SensorPacket)) return;
  SensorPacket p; memcpy(&p, data, sizeof(p));
  if (p.magic != MAGIC || p.type != TYPE_SENSOR) return;
  portENTER_CRITICAL(&mux); rxPkt = p; newData = true; portEXIT_CRITICAL(&mux);
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handleRecv(info->src_addr, data, len); }
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handleRecv(mac, data, len); }
#endif

void sendCommand() {
  CommandPacket p;
  p.magic = MAGIC; p.type = TYPE_CMD; p.seq = cmdSeq++;
  p.state = ctrl.state; p.gate = (uint8_t)(ctrl.gate + 0.5f); p.pump = ctrl.pumpPct;
  esp_now_send(PEER_MAC, (uint8_t *)&p, sizeof(p));
}

// ---------- โหมดทดสอบ State ----------
void printHelp() {
  Serial.println("# ===== คำสั่งทดสอบ Node2 (ส่งค่าจำลองให้ตรรกะจริง แล้วสั่ง Node1 ขับ Servo/ปั๊ม) =====");
  Serial.println("#  test open|prepare|rain|closed|flood|release   ทดสอบทีละ State (test rain ต้องตั้ง RAIN_ENABLED 1)");
  Serial.println("#  test auto                                    ไล่ผ่านทุก State อัตโนมัติ (~50 วินาที)");
  Serial.println("#  sim <H_A> <H_B> <rain>                       ใส่ค่าเอง เช่น  sim 6 1 4000   (หน่วย cm, rain = ADC)");
  Serial.println("#  test stop                                    กลับไปใช้ค่าเซนเซอร์จริง");
  Serial.println("#  status                                       ดูสถานะปัจจุบัน");
  Serial.println("#  fmt text|csv                                 รูปแบบข้อมูลที่ส่ง (text = อ่านง่าย, csv = สำหรับ pc_logger)");
  Serial.println("#  mac                                          แสดง MAC ของบอร์ดนี้ (ไว้ใส่ PEER_MAC ของอีกบอร์ด)");
}

void startSim() { simActive = true; lastSimMs = 0; }

void applyPreset(const char *name) {
  float a, b; uint16_t r = RAIN_DRY_ADC; State s;
  if      (!strcmp(name, "open"))    { a = 1.0f; b = 0.8f; s = ST_OPEN; }
  else if (!strcmp(name, "prepare")) { a = 3.5f; b = 1.0f; s = ST_PREPARE; }
  else if (!strcmp(name, "rain"))    { a = 2.5f; b = 0.5f; r = RAIN_WET_ADC; s = ST_OPEN; }
  else if (!strcmp(name, "closed"))  { a = 6.0f; b = 1.0f; s = ST_CLOSED; }
  else if (!strcmp(name, "flood"))   { a = 6.0f; b = 7.5f; s = ST_CLOSED; }
  else if (!strcmp(name, "release")) { a = 1.0f; b = 0.8f; s = ST_RELEASE; }
  else { Serial.println("# ไม่รู้จัก State นี้ (open|prepare|rain|closed|flood|release|auto|stop)"); return; }
  autoRun = false; simA = a; simB = b; simRain = r;
  ctrlForce(ctrl, s);
  startSim();
  Serial.printf("# TEST %s: H_A=%.1f H_B=%.1f rain=%u\n", name, a, b, r);
}

void stopSim() {
  simActive = false; autoRun = false;
  if (everData) ctrl.state = ST_LINK_LOST;      // ให้ตรรกะปรับ State ใหม่จากค่าจริงและลดบานช้าๆ
  else { ctrl = Ctrl(); sendCommand(); }
  Serial.println("# TEST stop -> ใช้ค่าเซนเซอร์จริง");
}

void handleLine(char *s) {
  for (char *q = s; *q; q++) *q = tolower(*q);
  float a, b; int r;
  if (!*s) return;
  if (!strcmp(s, "help") || !strcmp(s, "?")) printHelp();
  else if (!strcmp(s, "fmt csv")) { csvMode = true; Serial.println("# format = csv"); }
  else if (!strcmp(s, "fmt text")) { csvMode = false; Serial.println("# format = text"); }
  else if (!strcmp(s, "mac")) printMac();
  else if (!strcmp(s, "status")) {
    Serial.printf("# mode=%s state=%s gate=%.0f pump=%u eff=%.2f rain01=%.2f\n",
                  simActive ? (autoRun ? "SIM-AUTO" : "SIM") : "REAL", STATE_NAME[ctrl.state],
                  ctrl.gate, ctrl.pumpPct, ctrl.eff, ctrl.rain01);
  }
  else if (!strcmp(s, "test stop") || !strcmp(s, "test off") || !strcmp(s, "sim off")) stopSim();
  else if (!strcmp(s, "test auto")) {
    ctrl = Ctrl(); autoRun = true; autoStart = millis(); startSim();
    Serial.println("# TEST auto เริ่ม: OPEN -> PREPARE -> CLOSED -> FLOOD_ALERT -> CLOSED -> RELEASE -> OPEN");
  }
  else if (!strncmp(s, "test ", 5)) applyPreset(s + 5);
  else if (sscanf(s, "sim %f %f %d", &a, &b, &r) == 3) {
    autoRun = false; simA = a; simB = b; simRain = (uint16_t)constrain(r, 0, 4095); startSim();
    Serial.printf("# SIM H_A=%.1f H_B=%.1f rain=%u\n", simA, simB, simRain);
  }
  else Serial.println("# ไม่รู้จักคำสั่ง พิมพ์ help");
}

void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = ch;
  }
}

void simStep(uint32_t now) {                      // เรียกทุก 250 ms ตอนอยู่โหมดทดสอบ
  if (autoRun && !autoValues(now - autoStart, simA, simB, simRain)) {
    autoRun = false;
    Serial.println("# TEST auto จบแล้ว (ค้างค่าสุดท้าย) พิมพ์ test stop เพื่อกลับไปใช้เซนเซอร์จริง");
  }
  dispA = simA; dispB = simB; dispRain = simRain; dispFlags = 0x80;   // bit7 = ค่าจำลอง
  ctrlUpdate(ctrl, simA, simB, simRain, now);
  sendCommand();
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("# ESP-NOW init FAILED"); while (true) delay(1000); }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer; memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, PEER_MAC, 6); peer.channel = 0; peer.encrypt = false;
  esp_now_add_peer(&peer);
  printMac();
  Serial.println("# csv columns: ms,H_A_cm,H_B_cm,dH_cm,rain_adc,rain01,state,gate_deg,pump_pct,sensor_flags,link_age_ms");
  Serial.println("HEADER,ms,H_A_cm,H_B_cm,dH_cm,rain_adc,rain01,state,gate_deg,pump_pct,sensor_flags,link_age_ms");
  Serial.println("# waiting for Node1 ...   (พิมพ์ help เพื่อดูคำสั่งทดสอบ State)");
}

void loop() {
  uint32_t now = millis();
  pollSerial();

  if (newData) {
    SensorPacket p;
    portENTER_CRITICAL(&mux); p = rxPkt; newData = false; portEXIT_CRITICAL(&mux);
    everData = true; lastDataMs = now;
    if (!simActive) {                              // โหมดทดสอบ: ไม่สนค่าจริง
      dispA = p.hA; dispB = p.hB; dispRain = p.rainAdc; dispFlags = p.flags;
      ctrlUpdate(ctrl, p.hA, p.hB, p.rainAdc, now);
      sendCommand();
    }
  }

  if (simActive && now - lastSimMs >= 250) { lastSimMs = now; simStep(now); }

  if (!simActive && everData && (now - lastDataMs > LINK_TIMEOUT_MS)) {   // Failsafe
    if (ctrl.state != ST_LINK_LOST) ctrlLinkLost(ctrl);
    if (now - lastLostCmdMs >= 500) { lastLostCmdMs = now; sendCommand(); }
  }

  if (now - lastPrintMs >= 1000) {
    lastPrintMs = now;
    if (!everData && !simActive) {
      Serial.println("# waiting for Node1 ...");
    } else {
      unsigned long age = (unsigned long)(everData ? now - lastDataMs : 0);
      if (csvMode) {
        Serial.printf("DATA,%lu,%.1f,%.1f,%.1f,%u,%.2f,%s,%d,%u,%u,%lu\n",
                      (unsigned long)now, dispA, dispB, dispA - dispB,
                      dispRain, ctrl.rain01, STATE_NAME[ctrl.state],
                      (int)(ctrl.gate + 0.5f), ctrl.pumpPct, dispFlags, age);
      } else {
        Serial.printf("t=%lus | H_A=%.1fcm H_B=%.1fcm dH=%.1f | rain=%u%s | %s | gate=%ddeg pump=%u%% | sensorA=%s sensorB=%s | link=%lums%s\n",
                      (unsigned long)(now / 1000), dispA, dispB, dispA - dispB,
                      dispRain, RAIN_ENABLED ? "" : "(ไม่ใช้)", STATE_NAME[ctrl.state],
                      (int)(ctrl.gate + 0.5f), ctrl.pumpPct,
                      (dispFlags & 1) ? "FAIL" : "ok", (dispFlags & 2) ? "FAIL" : "ok",
                      age, (dispFlags & 0x80) ? " [SIM]" : "");
      }
    }
  }
}
