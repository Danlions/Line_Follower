#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include "SimpleMqtt.h"

// ===== PIN =====
// Out1 -> Out5 (kiri -> kanan). Balik urutan jika terpasang terbalik.
const int LINE[5] = {17, 16, 4, 2, 15};
#define FLAME_L 39                           // VN
#define FLAME_C 34
#define FLAME_R 35
#define IN1 33
#define IN2 25
#define IN3 26
#define IN4 27
#define ENA 32
#define ENB 14
#define PWM_CH_A 0
#define PWM_CH_B 1
#define PWM_CH_FAN 2
#define FAN_A 22
#define FAN_B 23
#define BUZZER 13
#define BTN 12
#define LED_BLUE1 5
#define LED_BLUE2 18
#define LED_WHITE 19
#define LED_RGB 21

// ===== WIFI & MQTT CONFIG (Dual Mode: AP + STA) =====
// AP selalu aktif (bisa diakses langsung dari HP di http://192.168.4.1)
const char* AP_SSID = "LineFollower-AP";
const char* AP_PASS = "12345678";
// WiFi utama untuk koneksi MQTT ke Laptop
String staSsid = "BACKBURNER";
String staPass = "BandungBondowoso";
// MQTT Broker (otomatis terdeteksi via UDP beacon dari Dashboard Laptop, fallback ke IP ini)
String mqttHost = "192.168.18.166";
uint16_t mqttPort = 1883;

WebServer server(80);
Preferences prefs;
WiFiUDP udpDiscovery;
SimpleMqttClient mqtt;
unsigned long lastMqttTryMs = 0;
unsigned long lastMqttPubMs = 0;
const uint16_t UDP_DISCOVERY_PORT = 18830;

// ===== KONFIGURASI KALIBRASI (disimpan di Flash/NVS) =====
struct Config {
  bool blackIsHigh = false;         // garis hitam LOW, lantai putih HIGH
  bool flameActiveLow = true;       // modul api umumnya LOW saat ada api
  int baseSpeed = 200;              // kecepatan lurus (0-255)
  int midSpeed = 135;               // kecepatan tikungan sedang (|error| >= 2)
  int sharpSpeed = 60;              // kecepatan tikungan tajam (|error| >= 3)
  int searchSpeed = 185;            // kecepatan putar cari garis
  float Kp = 45.0f;                 // Kp lurus
  float KpMid = 65.0f;              // Kp tikungan sedang
  float KpSharp = 85.0f;            // Kp sudut tajam
  float Kd = 150.0f;                // Kd
  float leftGain = 1.00f;           // kalibrasi roda kiri
  float rightGain = 1.00f;          // kalibrasi roda kanan
  unsigned long fanAfterMs = 2000;      // kipas lanjut setelah semua api padam
  unsigned long flameStopMs = 800;      // jeda berhenti total saat api terdeteksi sebelum kipas/putar
  unsigned long flameBrakeMs = 60;      // durasi rem aktif (pulsa mundur singkat) saat api terdeteksi
  int flameBrakePower = 160;            // kekuatan rem aktif saat api terdeteksi (0-255)
  unsigned long flameApproachMs = 0;    // durasi maju mendekat ke api setelah berhenti (0 = mati)
  int flameApproachSpeed = 130;         // kecepatan maju mendekat ke api (0-255)
  unsigned long flameCenterHoldMs = 120;// ekstra belok saat menuju sensor tengah agar pas di sumbu api
  int fanSpeed = 255;                   // kecepatan kipas maksimal (255 = 100% penuh)
  unsigned long allBlackStopMs = 450;   // batas semua hitam (00000) -> berhenti (> durasi perempatan)
  unsigned long lostTurnMs = 1200;      // batas cari garis setelah belok
  unsigned long lostStraightMs = 150;   // batas lurus di celah garis putus
  int sweepSpeed = 125;             // kecepatan putar arahkan kipas ke api (lebih bertenaga)
  int uturnSpeed = 175;             // kecepatan putar balik 240 derajat
  unsigned long uturnMinMs = 750;   // durasi minimum putar (lewat garis lama) sebelum cari garis balik
  unsigned long uturnMaxMs = 2400;  // batas maksimum U-turn (hingga ~240 derajat)
  int uturnDir = 1;                 // 1 = putar kanan, -1 = putar kiri
};

Config cfg;
const int weight[5] = {-4, -2, 0, 2, 4};

// ===== STATE MACHINE =====
enum RobotMode {
  MODE_IDLE = 0,          // Diam standby (tombol push tetap manual)
  MODE_MANUAL_RC,         // Kontrol manual D-Pad / joystick dari Dashboard
  MODE_MANUAL_LINE,       // Line follower manual (dari tombol push / dashboard)
  MODE_AUTO_GO,           // Misi auto: jalan ikut garis menuju zona api
  MODE_EXTINGUISH,        // Misi/Manual: memadamkan seluruh api di zona api
  MODE_UTURN,             // Misi auto: putar balik 180 derajat setelah api padam
  MODE_AUTO_RETURN,       // Misi auto: ikut garis kembali ke garis start
  MODE_TEST_STRAIGHT,     // Kalibrasi: tes jalan lurus 2 detik
  MODE_FLAME_CAL          // Kalibrasi Api: jalan/diam, langsung berhenti saat ada api
};

RobotMode mode = MODE_IDLE;
bool missionActive = false;  // true jika sedang menjalankan misi kamera (GO -> EXTINGUISH -> UTURN -> RETURN)

// State PID & tracking garis
bool seenLine = false;
float lastError = 0;
float dTerm = 0;
int lastDir = 0;             // -1 garis hilang ke kiri, 1 ke kanan
unsigned long lostTime = 0;
unsigned long straightSince = 0;
unsigned long allBlackSince = 0;
unsigned long fourSince = 0;
unsigned long threeSince = 0;
unsigned long crossLockUntil = 0;

// State aktuator (untuk telemetri)
int curMotorL = 0;
int curMotorR = 0;
bool curFan = false;
bool curLights = false;
bool curBlueLed = false;

// State non-blocking extinguish, uturn, manual watchdog, test straight
bool extWasOnLine = false;
bool extCentered = false;
bool extSawFireAfterStop = false;
int extLastTurnDir = 0;           // -1 kiri, 1 kanan (untuk ekstra dorongan ke tengah api)
unsigned long extNudgeUntilMs = 0;
unsigned long extLastSeen = 0;
unsigned long extStartMs = 0;
unsigned long flameDebounceSince = 0;
unsigned long uturnStartMs = 0;
unsigned long manualLastCmdMs = 0;
unsigned long testStraightEndMs = 0;
unsigned long missionStartMs = 0;
unsigned long lastMissionDurationMs = 0;
bool missionCompletedFlag = false;

// State visi kamera 3 sisi dari Laptop (Kiri, Tengah, Kanan)
bool camL = false;
bool camC = false;
bool camR = false;
bool camAutoEnabled = false;
unsigned long camLastUpdateMs = 0;
const unsigned long CAM_TIMEOUT_MS = 3000;

// Non-blocking beep queue
unsigned long beepOffAt = 0;
int beepRepeatLeft = 0;
int beepDurationMs = 80;
int beepPauseMs = 80;
unsigned long beepNextAt = 0;

// ===== HELPER MODE STRING =====
const char* modeName(RobotMode m) {
  switch (m) {
    case MODE_IDLE:          return "IDLE";
    case MODE_MANUAL_RC:     return "MANUAL_RC";
    case MODE_MANUAL_LINE:   return "MANUAL_LINE";
    case MODE_AUTO_GO:       return "AUTO_GO";
    case MODE_EXTINGUISH:    return "EXTINGUISH";
    case MODE_UTURN:         return "UTURN";
    case MODE_AUTO_RETURN:   return "AUTO_RETURN";
    case MODE_TEST_STRAIGHT: return "TEST_STRAIGHT";
    case MODE_FLAME_CAL:     return "FLAME_CAL";
    default:                 return "UNKNOWN";
  }
}

// ===== BUZZER NON-BLOCKING =====
void startBeep(int count, int durMs = 80, int pauseMs = 80) {
  if (count <= 0) return;
  digitalWrite(BUZZER, HIGH);
  beepDurationMs = durMs;
  beepPauseMs = pauseMs;
  beepOffAt = millis() + durMs;
  beepRepeatLeft = count - 1;
  beepNextAt = 0;
}

void updateBeep() {
  unsigned long now = millis();
  if (beepOffAt > 0 && now >= beepOffAt) {
    digitalWrite(BUZZER, LOW);
    beepOffAt = 0;
    if (beepRepeatLeft > 0) {
      beepNextAt = now + beepPauseMs;
    }
  }
  if (beepNextAt > 0 && now >= beepNextAt) {
    beepNextAt = 0;
    beepRepeatLeft--;
    digitalWrite(BUZZER, HIGH);
    beepOffAt = now + beepDurationMs;
  }
}

// ===== MOTOR & AKTUATOR =====
void setMotor(int left, int right) {
  left  = constrain((int)(left  * cfg.leftGain),  -255, 255);
  right = constrain((int)(right * cfg.rightGain), -255, 255);
  curMotorL = left;
  curMotorR = right;
  digitalWrite(IN1, left > 0);  digitalWrite(IN2, left < 0);
  digitalWrite(IN3, right > 0); digitalWrite(IN4, right < 0);
  ledcWrite(PWM_CH_A, abs(left));
  ledcWrite(PWM_CH_B, abs(right));
}

void stopMotor() { setMotor(0, 0); }

void setFan(bool on) {
  curFan = on;
  digitalWrite(FAN_A, HIGH);
  int duty = on ? constrain(255 - cfg.fanSpeed, 0, 255) : 255;
  ledcWrite(PWM_CH_FAN, duty);
}

void setLights(bool on) {
  curLights = on;
  digitalWrite(LED_WHITE, on);
  digitalWrite(LED_RGB, on);
}

void setBlueLed(bool on) {
  curBlueLed = on;
  digitalWrite(LED_BLUE1, on);
  digitalWrite(LED_BLUE2, on);
}

// ===== SENSOR =====
bool onLine(int i) {
  bool v = digitalRead(LINE[i]);
  return cfg.blackIsHigh ? v : !v;
}

bool flame(int pin) {
  int activeLevel = cfg.flameActiveLow ? LOW : HIGH;
  return digitalRead(pin) == activeLevel;
}

bool anyFlame() {
  return flame(FLAME_L) || flame(FLAME_C) || flame(FLAME_R);
}

bool camDataFresh() {
  return (camLastUpdateMs > 0) && (millis() - camLastUpdateMs < CAM_TIMEOUT_MS);
}

bool camAnyFlame() {
  return camDataFresh() && (camL || camC || camR);
}

// ===== STATE RESET & TRANSISI =====
void resetLineState() {
  seenLine = false;
  lastDir = 0;
  lastError = 0;
  dTerm = 0;
  lostTime = 0;
  straightSince = 0;
  allBlackSince = 0;
  fourSince = 0;
  threeSince = 0;
  crossLockUntil = 0;
  flameDebounceSince = 0;
}

void enterIdle(bool doBeep = true) {
  mode = MODE_IDLE;
  missionActive = false;
  stopMotor();
  setFan(false);
  setLights(false);
  setBlueLed(false);
  resetLineState();
  if (doBeep) startBeep(1, 80, 60);
}

void enterManualLine() {
  mode = MODE_MANUAL_LINE;
  missionActive = false;
  missionCompletedFlag = false;
  resetLineState();
  stopMotor();
  setFan(false);
  setBlueLed(false);
  setLights(true);
  startBeep(1, 80, 60);
}

void enterAutoMission() {
  mode = MODE_AUTO_GO;
  missionActive = true;
  missionCompletedFlag = false;
  missionStartMs = millis();
  resetLineState();
  stopMotor();
  setFan(false);
  setBlueLed(false);
  setLights(true);
  startBeep(2, 70, 70);
}

void enterExtinguish() {
  extWasOnLine = seenLine;
  extCentered = false;
  extSawFireAfterStop = false;
  extLastTurnDir = 0;
  extNudgeUntilMs = 0;
  extStartMs = millis();
  extLastSeen = millis();
  flameDebounceSince = 0;
  mode = MODE_EXTINGUISH;
  stopMotor();
  setFan(false);
  setBlueLed(true);
  startBeep(1, 80, 60);
}

void enterUTurn() {
  mode = MODE_UTURN;
  uturnStartMs = millis();
  setFan(false);
  setBlueLed(false);
  setLights(true);
  stopMotor();
  startBeep(2, 90, 70);
}

void enterAutoReturn() {
  mode = MODE_AUTO_RETURN;
  resetLineState();
  seenLine = true;
  lastDir = 0;
  setFan(false);
  setBlueLed(false);
  setLights(true);
}

// ===== PREFERENCES (FLASH STORAGE) =====
void loadConfig() {
  prefs.begin("lf_cfg", true);
  cfg.blackIsHigh    = prefs.getBool("blkHi", cfg.blackIsHigh);
  cfg.flameActiveLow = prefs.getBool("flmLo", cfg.flameActiveLow);
  cfg.baseSpeed      = prefs.getInt("baseSpd", cfg.baseSpeed);
  cfg.midSpeed       = prefs.getInt("midSpd", cfg.midSpeed);
  cfg.sharpSpeed     = prefs.getInt("shpSpd", cfg.sharpSpeed);
  cfg.searchSpeed    = prefs.getInt("srcSpd", cfg.searchSpeed);
  cfg.Kp             = prefs.getFloat("kp", cfg.Kp);
  cfg.KpMid          = prefs.getFloat("kpMid", cfg.KpMid);
  cfg.KpSharp        = prefs.getFloat("kpShp", cfg.KpSharp);
  cfg.Kd             = prefs.getFloat("kd", cfg.Kd);
  cfg.leftGain       = prefs.getFloat("lGain", cfg.leftGain);
  cfg.rightGain      = prefs.getFloat("rGain", cfg.rightGain);
  cfg.fanAfterMs     = prefs.getULong("fanAft", cfg.fanAfterMs);
  cfg.flameStopMs    = prefs.getULong("flmStp", cfg.flameStopMs);
  cfg.flameBrakeMs   = prefs.getULong("flmBrkMs", cfg.flameBrakeMs);
  cfg.flameBrakePower = prefs.getInt("flmBrkPw", cfg.flameBrakePower);
  cfg.flameApproachMs = prefs.getULong("flmAppMs", cfg.flameApproachMs);
  cfg.flameApproachSpeed = prefs.getInt("flmAppSp", cfg.flameApproachSpeed);
  cfg.flameCenterHoldMs = prefs.getULong("flmCtrMs", cfg.flameCenterHoldMs);
  cfg.fanSpeed       = prefs.getInt("fanSpd", cfg.fanSpeed);
  cfg.allBlackStopMs = prefs.getULong("allBlk", cfg.allBlackStopMs);
  cfg.lostTurnMs     = prefs.getULong("lstTrn", cfg.lostTurnMs);
  cfg.lostStraightMs = prefs.getULong("lstStr", cfg.lostStraightMs);
  cfg.sweepSpeed     = prefs.getInt("swpSpd", cfg.sweepSpeed);
  cfg.uturnSpeed     = prefs.getInt("utrSpd", cfg.uturnSpeed);
  cfg.uturnMinMs     = prefs.getULong("utrMin", cfg.uturnMinMs);
  cfg.uturnMaxMs     = prefs.getULong("utrMax", cfg.uturnMaxMs);
  cfg.uturnDir       = prefs.getInt("utrDir", cfg.uturnDir);
  String savedSsid   = prefs.getString("staSsid", "");
  String savedPass   = prefs.getString("staPass", "");
  if (savedSsid.length() > 0) {
    staSsid = savedSsid;
    staPass = savedPass;
  }
  String savedMqttHost = prefs.getString("mqttHost", "");
  uint16_t savedMqttPort = (uint16_t)prefs.getUInt("mqttPort", mqttPort);
  if (savedMqttHost.length() > 0) mqttHost = savedMqttHost;
  if (savedMqttPort > 0) mqttPort = savedMqttPort;
  prefs.end();
}

void saveWifiCreds(const String& ssid, const String& pass) {
  staSsid = ssid;
  staPass = pass;
  prefs.begin("lf_cfg", false);
  prefs.putString("staSsid", staSsid);
  prefs.putString("staPass", staPass);
  String savedMqttHost = prefs.getString("mqttHost", "");
  uint16_t savedMqttPort = (uint16_t)prefs.getUInt("mqttPort", mqttPort);
  if (savedMqttHost.length() > 0) mqttHost = savedMqttHost;
  if (savedMqttPort > 0) mqttPort = savedMqttPort;
  prefs.end();
}

void connectStaIfConfigured(bool blockingWait = false) {
  if (staSsid.length() == 0) return;
  Serial.printf("[WiFi STA] Menghubungkan ke '%s'...\n", staSsid.c_str());
  WiFi.begin(staSsid.c_str(), staPass.c_str());
  if (!blockingWait) return; // Non-blocking saat boot agar tombol manual langsung aktif!
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6000) {
    delay(200);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi STA] Terhubung! IP: %s | mDNS: http://linefollower.local\n",
                  WiFi.localIP().toString().c_str());
    MDNS.end();
    MDNS.begin("linefollower");
  } else {
    Serial.println("[WiFi STA] Gagal terhubung (AP tetap aktif di 192.168.4.1)");
  }
}

void saveConfig() {
  prefs.begin("lf_cfg", false);
  prefs.putBool("blkHi", cfg.blackIsHigh);
  prefs.putBool("flmLo", cfg.flameActiveLow);
  prefs.putInt("baseSpd", cfg.baseSpeed);
  prefs.putInt("midSpd", cfg.midSpeed);
  prefs.putInt("shpSpd", cfg.sharpSpeed);
  prefs.putInt("srcSpd", cfg.searchSpeed);
  prefs.putFloat("kp", cfg.Kp);
  prefs.putFloat("kpMid", cfg.KpMid);
  prefs.putFloat("kpShp", cfg.KpSharp);
  prefs.putFloat("kd", cfg.Kd);
  prefs.putFloat("lGain", cfg.leftGain);
  prefs.putFloat("rGain", cfg.rightGain);
  prefs.putULong("fanAft", cfg.fanAfterMs);
  prefs.putULong("flmStp", cfg.flameStopMs);
  prefs.putULong("flmBrkMs", cfg.flameBrakeMs);
  prefs.putInt("flmBrkPw", cfg.flameBrakePower);
  prefs.putULong("flmAppMs", cfg.flameApproachMs);
  prefs.putInt("flmAppSp", cfg.flameApproachSpeed);
  prefs.putULong("flmCtrMs", cfg.flameCenterHoldMs);
  prefs.putInt("fanSpd", cfg.fanSpeed);
  prefs.putULong("allBlk", cfg.allBlackStopMs);
  prefs.putULong("lstTrn", cfg.lostTurnMs);
  prefs.putULong("lstStr", cfg.lostStraightMs);
  prefs.putInt("swpSpd", cfg.sweepSpeed);
  prefs.putInt("utrSpd", cfg.uturnSpeed);
  prefs.putULong("utrMin", cfg.uturnMinMs);
  prefs.putULong("utrMax", cfg.uturnMaxMs);
  prefs.putInt("utrDir", cfg.uturnDir);
  String savedMqttHost = prefs.getString("mqttHost", "");
  uint16_t savedMqttPort = (uint16_t)prefs.getUInt("mqttPort", mqttPort);
  if (savedMqttHost.length() > 0) mqttHost = savedMqttHost;
  if (savedMqttPort > 0) mqttPort = savedMqttPort;
  prefs.end();
}

void resetConfigDefaults() {
  cfg = Config();
  saveConfig();
}

// ===== LIGHTWEIGHT JSON PARSERS (tanpa library eksternal) =====
int findJsonKey(const String& body, const char* key) {
  String pat = String("\"") + key + "\"";
  int idx = body.indexOf(pat);
  if (idx < 0) return -1;
  int colon = body.indexOf(':', idx + pat.length());
  if (colon < 0) return -1;
  int pos = colon + 1;
  while (pos < (int)body.length() && (body[pos] == ' ' || body[pos] == '\t' || body[pos] == '\n' || body[pos] == '\r')) {
    pos++;
  }
  return pos;
}

bool jsonGetFloat(const String& body, const char* key, float& out) {
  int pos = findJsonKey(body, key);
  if (pos < 0) return false;
  int end = pos;
  while (end < (int)body.length() && (isDigit(body[end]) || body[end] == '-' || body[end] == '+' || body[end] == '.')) end++;
  if (end == pos) return false;
  out = body.substring(pos, end).toFloat();
  return true;
}

bool jsonGetInt(const String& body, const char* key, int& out) {
  float f = 0;
  if (!jsonGetFloat(body, key, f)) return false;
  out = (int)roundf(f);
  return true;
}

bool jsonGetULong(const String& body, const char* key, unsigned long& out) {
  float f = 0;
  if (!jsonGetFloat(body, key, f)) return false;
  if (f < 0) f = 0;
  out = (unsigned long)f;
  return true;
}

bool jsonGetBool(const String& body, const char* key, bool& out) {
  int pos = findJsonKey(body, key);
  if (pos < 0) return false;
  if (body.startsWith("true", pos) || body.startsWith("1", pos)) { out = true; return true; }
  if (body.startsWith("false", pos) || body.startsWith("0", pos)) { out = false; return true; }
  return false;
}

bool jsonGetString(const String& body, const char* key, String& out) {
  int pos = findJsonKey(body, key);
  if (pos < 0 || pos >= (int)body.length() || body[pos] != '\"') return false;
  int end = body.indexOf('\"', pos + 1);
  if (end < 0) return false;
  out = body.substring(pos + 1, end);
  return true;
}

// ===== HTTP CORS & API HANDLERS =====
void sendCORS() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Access-Control-Allow-Private-Network", "true");
}

void handleOptions() {
  sendCORS();
  server.send(204);
}

String buildConfigJson() {
  String s = "{";
  s += "\"blackIsHigh\":" + String(cfg.blackIsHigh ? "true" : "false") + ",";
  s += "\"flameActiveLow\":" + String(cfg.flameActiveLow ? "true" : "false") + ",";
  s += "\"baseSpeed\":" + String(cfg.baseSpeed) + ",";
  s += "\"midSpeed\":" + String(cfg.midSpeed) + ",";
  s += "\"sharpSpeed\":" + String(cfg.sharpSpeed) + ",";
  s += "\"searchSpeed\":" + String(cfg.searchSpeed) + ",";
  s += "\"Kp\":" + String(cfg.Kp, 2) + ",";
  s += "\"KpMid\":" + String(cfg.KpMid, 2) + ",";
  s += "\"KpSharp\":" + String(cfg.KpSharp, 2) + ",";
  s += "\"Kd\":" + String(cfg.Kd, 2) + ",";
  s += "\"leftGain\":" + String(cfg.leftGain, 2) + ",";
  s += "\"rightGain\":" + String(cfg.rightGain, 2) + ",";
  s += "\"fanAfterMs\":" + String(cfg.fanAfterMs) + ",";
  s += "\"flameStopMs\":" + String(cfg.flameStopMs) + ",";
  s += "\"flameBrakeMs\":" + String(cfg.flameBrakeMs) + ",";
  s += "\"flameBrakePower\":" + String(cfg.flameBrakePower) + ",";
  s += "\"flameApproachMs\":" + String(cfg.flameApproachMs) + ",";
  s += "\"flameApproachSpeed\":" + String(cfg.flameApproachSpeed) + ",";
  s += "\"flameCenterHoldMs\":" + String(cfg.flameCenterHoldMs) + ",";
  s += "\"fanSpeed\":" + String(cfg.fanSpeed) + ",";
  s += "\"allBlackStopMs\":" + String(cfg.allBlackStopMs) + ",";
  s += "\"lostTurnMs\":" + String(cfg.lostTurnMs) + ",";
  s += "\"lostStraightMs\":" + String(cfg.lostStraightMs) + ",";
  s += "\"sweepSpeed\":" + String(cfg.sweepSpeed) + ",";
  s += "\"uturnSpeed\":" + String(cfg.uturnSpeed) + ",";
  s += "\"uturnMinMs\":" + String(cfg.uturnMinMs) + ",";
  s += "\"uturnMaxMs\":" + String(cfg.uturnMaxMs) + ",";
  s += "\"uturnDir\":" + String(cfg.uturnDir) + ",";
  s += "\"mqttHost\":\"" + mqttHost + "\",";
  s += "\"mqttPort\":" + String(mqttPort);
  s += "}";
  return s;
}

String buildStatusJson() {
  String s = "{";
  s += "\"mode\":\"" + String(modeName(mode)) + "\",";
  s += "\"missionActive\":" + String(missionActive ? "true" : "false") + ",";
  s += "\"missionCompleted\":" + String(missionCompletedFlag ? "true" : "false") + ",";
  s += "\"lastMissionMs\":" + String(lastMissionDurationMs) + ",";
  s += "\"line\":[";
  for (int i = 0; i < 5; i++) {
    s += String(onLine(i) ? 1 : 0);
    if (i < 4) s += ",";
  }
  s += "],\"rawLine\":[";
  for (int i = 0; i < 5; i++) {
    s += String(digitalRead(LINE[i]));
    if (i < 4) s += ",";
  }
  s += "],\"flame\":[";
  s += String(flame(FLAME_L) ? 1 : 0) + ",";
  s += String(flame(FLAME_C) ? 1 : 0) + ",";
  s += String(flame(FLAME_R) ? 1 : 0) + "],";
  s += "\"rawFlame\":[";
  s += String(digitalRead(FLAME_L)) + ",";
  s += String(digitalRead(FLAME_C)) + ",";
  s += String(digitalRead(FLAME_R)) + "],";
  s += "\"cam\":[";
  s += String(camDataFresh() && camL ? 1 : 0) + ",";
  s += String(camDataFresh() && camC ? 1 : 0) + ",";
  s += String(camDataFresh() && camR ? 1 : 0) + "],";
  s += "\"camFresh\":" + String(camDataFresh() ? "true" : "false") + ",";
  s += "\"camAuto\":" + String(camAutoEnabled ? "true" : "false") + ",";
  s += "\"motorL\":" + String(curMotorL) + ",";
  s += "\"motorR\":" + String(curMotorR) + ",";
  s += "\"fan\":" + String(curFan ? "true" : "false") + ",";
  s += "\"lights\":" + String(curLights ? "true" : "false") + ",";
  s += "\"blueLed\":" + String(curBlueLed ? "true" : "false") + ",";
  s += "\"error\":" + String(lastError, 2) + ",";
  s += "\"lastDir\":" + String(lastDir) + ",";
  s += "\"seenLine\":" + String(seenLine ? "true" : "false") + ",";
  s += "\"uptimeMs\":" + String(millis()) + ",";
  s += "\"clients\":" + String(WiFi.softAPgetStationNum()) + ",";
  s += "\"staConnected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  s += "\"staIp\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("")) + "\",";
  s += "\"staSsid\":\"" + staSsid + "\",";
  s += "\"mqttConnected\":" + String(mqtt.connected() ? "true" : "false") + ",";
  s += "\"mqttHost\":\"" + mqttHost + "\"";
  s += "}";
  return s;
}

void publishStatusMqtt() {
  if (mqtt.connected()) {
    mqtt.publish("lf/status", buildStatusJson());
  }
}

void publishConfigMqtt() {
  if (mqtt.connected()) {
    mqtt.publish("lf/config", buildConfigJson(), true);
  }
}

void handleApiStatus() {
  sendCORS();
  server.send(200, "application/json", buildStatusJson());
}

void handleApiGetConfig() {
  sendCORS();
  server.send(200, "application/json", buildConfigJson());
}

void applyConfigJson(const String& body, bool forceSave = false) {
  bool bv; int iv; float fv; unsigned long uv;

  if (jsonGetBool(body, "blackIsHigh", bv))     cfg.blackIsHigh = bv;
  if (jsonGetBool(body, "flameActiveLow", bv))  cfg.flameActiveLow = bv;
  if (jsonGetInt(body, "baseSpeed", iv))        cfg.baseSpeed = constrain(iv, 40, 255);
  if (jsonGetInt(body, "midSpeed", iv))         cfg.midSpeed = constrain(iv, 30, 255);
  if (jsonGetInt(body, "sharpSpeed", iv))       cfg.sharpSpeed = constrain(iv, 0, 255);
  if (jsonGetInt(body, "searchSpeed", iv))      cfg.searchSpeed = constrain(iv, 60, 255);
  if (jsonGetFloat(body, "Kp", fv))             cfg.Kp = constrain(fv, 0.0f, 300.0f);
  if (jsonGetFloat(body, "KpMid", fv))          cfg.KpMid = constrain(fv, 0.0f, 300.0f);
  if (jsonGetFloat(body, "KpSharp", fv))        cfg.KpSharp = constrain(fv, 0.0f, 300.0f);
  if (jsonGetFloat(body, "Kd", fv))             cfg.Kd = constrain(fv, 0.0f, 500.0f);
  if (jsonGetFloat(body, "leftGain", fv))       cfg.leftGain = constrain(fv, 0.5f, 1.5f);
  if (jsonGetFloat(body, "rightGain", fv))      cfg.rightGain = constrain(fv, 0.5f, 1.5f);
  if (jsonGetULong(body, "fanAfterMs", uv))     cfg.fanAfterMs = constrain(uv, 200UL, 15000UL);
  if (jsonGetULong(body, "flameStopMs", uv))    cfg.flameStopMs = constrain(uv, 0UL, 5000UL);
  if (jsonGetULong(body, "flameBrakeMs", uv))   cfg.flameBrakeMs = constrain(uv, 0UL, 400UL);
  if (jsonGetInt(body, "flameBrakePower", iv))  cfg.flameBrakePower = constrain(iv, 0, 255);
  if (jsonGetULong(body, "flameApproachMs", uv)) cfg.flameApproachMs = constrain(uv, 0UL, 2000UL);
  if (jsonGetInt(body, "flameApproachSpeed", iv)) cfg.flameApproachSpeed = constrain(iv, 50, 255);
  if (jsonGetULong(body, "flameCenterHoldMs", uv)) cfg.flameCenterHoldMs = constrain(uv, 0UL, 500UL);
  if (jsonGetInt(body, "fanSpeed", iv))         cfg.fanSpeed = constrain(iv, 80, 255);
  if (jsonGetULong(body, "allBlackStopMs", uv)) cfg.allBlackStopMs = constrain(uv, 150UL, 3000UL);
  if (jsonGetULong(body, "lostTurnMs", uv))     cfg.lostTurnMs = constrain(uv, 200UL, 5000UL);
  if (jsonGetULong(body, "lostStraightMs", uv)) cfg.lostStraightMs = constrain(uv, 50UL, 2000UL);
  if (jsonGetInt(body, "sweepSpeed", iv))       cfg.sweepSpeed = constrain(iv, 50, 220);
  if (jsonGetInt(body, "uturnSpeed", iv))       cfg.uturnSpeed = constrain(iv, 80, 255);
  if (jsonGetULong(body, "uturnMinMs", uv))     cfg.uturnMinMs = constrain(uv, 100UL, 3000UL);
  if (jsonGetULong(body, "uturnMaxMs", uv))     cfg.uturnMaxMs = constrain(uv, 400UL, 5000UL);
  if (jsonGetInt(body, "uturnDir", iv))         cfg.uturnDir = (iv < 0) ? -1 : 1;

  bool doReset = false;
  if (jsonGetBool(body, "reset", bv) && bv) {
    resetConfigDefaults();
    startBeep(2, 50, 50);
    doReset = true;
  }

  bool doSave = forceSave;
  if (jsonGetBool(body, "save", bv) && bv) doSave = true;
  if (doSave && !doReset) {
    saveConfig();
    startBeep(1, 50, 50);
  }
  publishConfigMqtt();
}

void handleApiPostConfig() {
  sendCORS();
  String body = server.arg("plain");
  bool forceSave = server.hasArg("save") && server.arg("save") == "1";
  applyConfigJson(body, forceSave);
  server.send(200, "application/json", buildConfigJson());
}

void handleApiResetConfig() {
  sendCORS();
  resetConfigDefaults();
  startBeep(2, 50, 50);
  publishConfigMqtt();
  server.send(200, "application/json", buildConfigJson());
}

void applyVisionJson(const String& body) {
  bool b;
  if (jsonGetBool(body, "l", b)) camL = b;
  if (jsonGetBool(body, "c", b)) camC = b;
  if (jsonGetBool(body, "r", b)) camR = b;
  if (jsonGetBool(body, "auto", b)) camAutoEnabled = b;
  camLastUpdateMs = millis();

  String cmd;
  if (jsonGetString(body, "cmd", cmd)) {
    if (cmd == "start_mission") {
      if (mode == MODE_IDLE) {
        enterAutoMission();
      }
    } else if (cmd == "return_start") {
      if (mode == MODE_EXTINGUISH || mode == MODE_AUTO_GO) {
        missionActive = true;
        enterUTurn();
      }
    } else if (cmd == "stop") {
      enterIdle(true);
    }
  } else if (camAutoEnabled && (camL || camC || camR) && mode == MODE_IDLE) {
    enterAutoMission();
  }
}

void handleApiVision() {
  sendCORS();
  applyVisionJson(server.arg("plain"));
  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"" + String(modeName(mode)) + "\"}");
}

void applyManualJson(const String& body) {
  bool bv; int l = 0, r = 0;

  if (jsonGetBool(body, "stop", bv) && bv) {
    enterIdle(false);
    return;
  }
  if (jsonGetBool(body, "beep", bv) && bv) startBeep(1, 100, 50);
  if (jsonGetBool(body, "fan", bv))        setFan(bv);
  if (jsonGetBool(body, "lights", bv))     setLights(bv);
  if (jsonGetBool(body, "blueLed", bv))    setBlueLed(bv);

  if (jsonGetBool(body, "testStraight", bv) && bv) {
    mode = MODE_TEST_STRAIGHT;
    missionActive = false;
    setFan(false);
    setLights(true);
    setMotor(cfg.baseSpeed, cfg.baseSpeed);
    testStraightEndMs = millis() + 2000;
    return;
  }

  if (jsonGetBool(body, "testUTurn", bv) && bv) {
    missionActive = false;
    enterUTurn();
    return;
  }

  bool hasL = jsonGetInt(body, "left", l);
  bool hasR = jsonGetInt(body, "right", r);
  if (hasL || hasR) {
    mode = MODE_MANUAL_RC;
    missionActive = false;
    manualLastCmdMs = millis();
    setMotor(l, r);
  }
}

void handleApiManual() {
  sendCORS();
  applyManualJson(server.arg("plain"));
  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"" + String(modeName(mode)) + "\"}");
}

bool applyModeString(const String& m) {
  if (m == "IDLE")             enterIdle(true);
  else if (m == "MANUAL_LINE") enterManualLine();
  else if (m == "AUTO_GO")     enterAutoMission();
  else if (m == "EXTINGUISH")  enterExtinguish();
  else if (m == "UTURN")       enterUTurn();
  else if (m == "AUTO_RETURN") { missionActive = true; enterAutoReturn(); }
  else if (m == "MANUAL_RC")   { mode = MODE_MANUAL_RC; missionActive = false; manualLastCmdMs = millis(); stopMotor(); setFan(false); }
  else if (m == "FLAME_CAL")   {
    mode = MODE_FLAME_CAL;
    missionActive = false;
    resetLineState();
    stopMotor();
    setFan(false);
    setBlueLed(false);
    setLights(true);
    startBeep(1, 80, 60);
  }
  else return false;
  publishStatusMqtt();
  return true;
}

void handleApiMode() {
  sendCORS();
  String body = server.arg("plain");
  String m;
  if (!jsonGetString(body, "mode", m)) {
    server.send(400, "application/json", "{\"error\":\"missing mode\"}");
    return;
  }
  if (!applyModeString(m)) {
    server.send(400, "application/json", "{\"error\":\"invalid mode\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"" + String(modeName(mode)) + "\"}");
}

void onMqttMessage(const String& topic, const String& payload);

void handleApiWifi() {
  sendCORS();
  String body = server.arg("plain");
  String ssid, pass;
  if (!jsonGetString(body, "ssid", ssid)) {
    server.send(400, "application/json", "{\"error\":\"missing ssid\"}");
    return;
  }
  jsonGetString(body, "pass", pass);
  saveWifiCreds(ssid, pass);
  connectStaIfConfigured();
  udpDiscovery.begin(UDP_DISCOVERY_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setServer(mqttHost, mqttPort);
  String resp = "{";
  resp += "\"ok\":true,";
  resp += "\"staConnected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  resp += "\"staIp\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("")) + "\"";
  resp += "}";
  server.send(200, "application/json", resp);
}

// Halaman Mini-Dashboard lengkap langsung di http://192.168.4.1/ untuk akses langsung dari HP
const char MOBILE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="id"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>Line Follower — Kontrol &amp; Kalibrasi HP</title>
<style>
*{box-sizing:border-box;font-family:system-ui,sans-serif}body{margin:0;background:#0b0f17;color:#e6edf7;padding:12px}
h2{margin:0 0 8px;font-size:1.02rem}.card{background:#121826;border:1px solid #26324a;border-radius:12px;padding:12px;margin-bottom:12px}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}.badge{padding:3px 10px;border-radius:99px;background:#1e293b;font-weight:700;font-size:.8rem}
.dpad{display:grid;grid-template-columns:repeat(3,72px);gap:8px;justify-content:center;margin:10px 0}
button{border:1px solid #334155;background:#192235;color:#fff;border-radius:10px;padding:11px;font-weight:700;font-size:.86rem;touch-action:none}
button:active{background:#3b82f6}.stop{background:#ef4444;border-color:#ef4444;width:100%;margin-bottom:10px;padding:14px}
.ok{background:#10b981;color:#042f2e;border:none}.pri{background:#3b82f6;border:none}.dng{background:#dc2626;border:none}
.sens{display:flex;gap:6px;margin:8px 0}.sb{flex:1;text-align:center;padding:6px;border-radius:6px;background:#060911;border:1px solid #26324a;font-size:.78rem}
.sb.on{background:#3b82f6}.sb.fire{background:#ef4444}
input,select{width:100%;padding:8px;border-radius:8px;border:1px solid #26324a;background:#060911;color:#fff;margin:3px 0 6px;font-size:.86rem}
small{color:#8ea0be;font-size:.76rem}label{display:block;font-size:.75rem;color:#94a3b8;margin-top:4px}
.g2{display:grid;grid-template-columns:1fr 1fr;gap:8px}.g3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px}
.stp{display:flex;gap:5px;align-items:center}.stp button{padding:8px 10px;flex-shrink:0}.stp input{text-align:center;margin:0;font-family:monospace}
details summary{cursor:pointer;font-weight:700;font-size:.88rem;padding:4px 0;color:#93c5fd}
.msg{margin-top:6px;font-size:.8rem;color:#34d399;min-height:1.1em}
</style></head><body>
<div class="card">
  <div class="row" style="justify-content:space-between">
    <h2>🔥 Line Follower — HP</h2>
    <span id="md" class="badge">IDLE</span>
  </div>
  <small id="ipinfo">AP: 192.168.4.1</small>
  <div class="sens"><div class="sb" id="l0">S1</div><div class="sb" id="l1">S2</div><div class="sb" id="l2">S3</div><div class="sb" id="l3">S4</div><div class="sb" id="l4">S5</div></div>
  <div class="sens"><div class="sb" id="f0">API L</div><div class="sb" id="f1">API C</div><div class="sb" id="f2">API R</div></div>
</div>
<button class="stop" onclick="post('/api/manual',{stop:true})">⛔ EMERGENCY STOP</button>
<div class="card">
  <h2>🎮 Kontrol Manual</h2>
  <div class="dpad">
    <button onpointerdown="go(60,175)" onpointerup="stp()" onpointercancel="stp()">↖</button>
    <button class="pri" onpointerdown="go(175,175)" onpointerup="stp()" onpointercancel="stp()">▲</button>
    <button onpointerdown="go(175,60)" onpointerup="stp()" onpointercancel="stp()">↗</button>
    <button class="pri" onpointerdown="go(-150,150)" onpointerup="stp()" onpointercancel="stp()">◀</button>
    <button style="background:#ef4444" onclick="post('/api/manual',{stop:true})">■</button>
    <button class="pri" onpointerdown="go(150,-150)" onpointerup="stp()" onpointercancel="stp()">▶</button>
    <button onpointerdown="go(-60,-175)" onpointerup="stp()" onpointercancel="stp()">↙</button>
    <button class="pri" onpointerdown="go(-175,-175)" onpointerup="stp()" onpointercancel="stp()">▼</button>
    <button onpointerdown="go(-175,-60)" onpointerup="stp()" onpointercancel="stp()">↘</button>
  </div>
  <div class="row">
    <button style="flex:1" id="bfan" onclick="post('/api/manual',{fan:!st.fan})">🌀 Kipas</button>
    <button style="flex:1" id="blgt" onclick="post('/api/manual',{lights:!st.lights})">💡 Lampu</button>
    <button style="flex:1" class="ok" onclick="post('/api/mode',{mode:'MANUAL_LINE'})">▶ Ikut Garis</button>
  </div>
  <div class="row" style="margin-top:8px">
    <button style="flex:1" onclick="post('/api/manual',{testStraight:true})">📏 Tes Lurus</button>
    <button style="flex:1" onclick="post('/api/manual',{testUTurn:true})">🔄 Tes U-Turn</button>
    <button style="flex:1" onclick="post('/api/mode',{mode:'AUTO_GO'})">🚀 Misi Auto</button>
  </div>
</div>

<div class="card">
  <h2>⚙️ Kalibrasi &amp; Settings</h2>
  <small>Tes lurus belok ke <b>kanan</b> → turunkan <b>Left Gain</b>. Belok ke <b>kiri</b> → turunkan <b>Right Gain</b>.</small>
  <div class="g2" style="margin-top:6px">
    <div>
      <label>Left Gain</label>
      <div class="stp">
        <button onclick="nudge('leftGain',-0.02)">-</button>
        <input id="c_leftGain" type="number" step="0.01" value="1.00">
        <button onclick="nudge('leftGain',0.02)">+</button>
      </div>
    </div>
    <div>
      <label>Right Gain</label>
      <div class="stp">
        <button onclick="nudge('rightGain',-0.02)">-</button>
        <input id="c_rightGain" type="number" step="0.01" value="1.00">
        <button onclick="nudge('rightGain',0.02)">+</button>
      </div>
    </div>
  </div>

  <details style="margin-top:10px">
    <summary>Pengaturan Lengkap (Speed, PID, U-Turn &amp; Sensor)</summary>
    <div class="g3" style="margin-top:6px">
      <div><label>Base Speed</label><input id="c_baseSpeed" type="number"></div>
      <div><label>Mid Speed</label><input id="c_midSpeed" type="number"></div>
      <div><label>Sharp Speed</label><input id="c_sharpSpeed" type="number"></div>
      <div><label>Search Speed</label><input id="c_searchSpeed" type="number"></div>
      <div><label>Sweep Speed</label><input id="c_sweepSpeed" type="number"></div>
      <div><label>Kd</label><input id="c_Kd" type="number"></div>
      <div><label>Kp Lurus</label><input id="c_Kp" type="number"></div>
      <div><label>Kp Mid</label><input id="c_KpMid" type="number"></div>
      <div><label>Kp Sharp</label><input id="c_KpSharp" type="number"></div>
      <div><label>U-Turn Spd</label><input id="c_uturnSpeed" type="number"></div>
      <div><label>U-Turn Min</label><input id="c_uturnMinMs" type="number"></div>
      <div><label>U-Turn Max</label><input id="c_uturnMaxMs" type="number"></div>
      <div><label>Arah U-Turn</label><select id="c_uturnDir"><option value="1">Kanan</option><option value="-1">Kiri</option></select></div>
      <div><label>Fan After ms</label><input id="c_fanAfterMs" type="number"></div>
      <div><label>Fan Speed</label><input id="c_fanSpeed" type="number"></div>
      <div><label>Stop Api ms</label><input id="c_flameStopMs" type="number"></div>
      <div><label>Rem Api ms</label><input id="c_flameBrakeMs" type="number"></div>
      <div><label>Rem Power</label><input id="c_flameBrakePower" type="number"></div>
      <div><label>Maju Api ms</label><input id="c_flameApproachMs" type="number"></div>
      <div><label>Maju Spd</label><input id="c_flameApproachSpeed" type="number"></div>
      <div><label>Belok Hold ms</label><input id="c_flameCenterHoldMs" type="number"></div>
      <div><label>00000 Stop ms</label><input id="c_allBlackStopMs" type="number"></div>
      <div><label>Lost Str ms</label><input id="c_lostStraightMs" type="number"></div>
      <div><label>Lost Trn ms</label><input id="c_lostTurnMs" type="number"></div>
      <div><label>Garis Hitam</label><select id="c_blackIsHigh"><option value="false">LOW</option><option value="true">HIGH</option></select></div>
      <div><label>Sensor Api</label><select id="c_flameActiveLow"><option value="true">LOW</option><option value="false">HIGH</option></select></div>
    </div>
  </details>

  <div class="row" style="margin-top:10px">
    <button style="flex:1" class="pri" onclick="saveCfg(false)">✓ Terapkan</button>
    <button style="flex:1" class="ok" onclick="saveCfg(true)">💾 Simpan Flash</button>
    <button class="dng" onclick="resetCfg()">↺ Reset</button>
  </div>
  <div id="cmsg" class="msg"></div>
</div>

<div class="card">
  <h2>📶 Hubungkan ESP32 ke WiFi Laptop / Hotspot HP</h2>
  <small>Agar laptop tidak perlu ganti WiFi, masukkan WiFi yang sedang dipakai laptop (atau Hotspot HP):</small>
  <input id="ssid" placeholder="Nama WiFi (SSID)">
  <input id="pass" type="password" placeholder="Password WiFi">
  <button class="pri" style="width:100%" onclick="saveWifi()">Hubungkan &amp; Simpan</button>
  <div id="wmsg" class="msg"></div>
</div>
<script>
let st={fan:false,lights:false},hb=null;
const keys=[['leftGain','f'],['rightGain','f'],['baseSpeed','i'],['midSpeed','i'],['sharpSpeed','i'],
  ['searchSpeed','i'],['sweepSpeed','i'],['Kp','f'],['KpMid','f'],['KpSharp','f'],['Kd','f'],
  ['uturnSpeed','i'],['uturnMinMs','i'],['uturnMaxMs','i'],['uturnDir','i'],
  ['fanAfterMs','i'],['fanSpeed','i'],['flameStopMs','i'],['flameBrakeMs','i'],['flameBrakePower','i'],['flameApproachMs','i'],['flameApproachSpeed','i'],['flameCenterHoldMs','i'],['allBlackStopMs','i'],['lostStraightMs','i'],['lostTurnMs','i'],['blackIsHigh','b'],['flameActiveLow','b']];
async function post(u,b){try{const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});return r.json();}catch(e){}}
function go(l,r){post('/api/manual',{left:l,right:r});clearInterval(hb);hb=setInterval(()=>post('/api/manual',{left:l,right:r}),250);}
function stp(){clearInterval(hb);post('/api/manual',{left:0,right:0});}
function fillCfg(c){
  keys.forEach(([k,t])=>{const el=document.getElementById('c_'+k);if(!el||c[k]===undefined)return;
    if(t==='b')el.value=c[k]?'true':'false';
    else if(t==='f')el.value=Number(c[k]).toFixed(k.includes('Gain')?2:0);
    else el.value=c[k];
  });
}
async function loadCfg(){try{fillCfg(await(await fetch('/api/config')).json());}catch(e){}}
function nudge(k,d){
  const el=document.getElementById('c_'+k);
  el.value=Math.max(0.5,Math.min(1.5,parseFloat(el.value||'1')+d)).toFixed(2);
  saveCfg(false);
}
async function saveCfg(flash){
  const b={save:flash};
  keys.forEach(([k,t])=>{const v=document.getElementById('c_'+k).value;
    b[k]=t==='b'?(v==='true'):(t==='f'?parseFloat(v):parseInt(v,10));
  });
  const res=await post('/api/config'+(flash?'?save=1':''),b);
  if(res){fillCfg(res);document.getElementById('cmsg').textContent=flash?'💾 Tersimpan permanen ke Flash!':'✓ Diterapkan ke RAM (coba Tes Lurus!)';}
}
async function resetCfg(){
  if(!confirm('Reset kalibrasi ke default?'))return;
  const res=await post('/api/config/reset',{});
  if(res){fillCfg(res);document.getElementById('cmsg').textContent='↺ Direset ke default';}
}
async function saveWifi(){
  document.getElementById('wmsg').textContent='Menghubungkan ESP32... (tunggu ±5 detik)';
  const res=await post('/api/wifi',{ssid:document.getElementById('ssid').value,pass:document.getElementById('pass').value});
  if(res&&res.staConnected)document.getElementById('wmsg').textContent='Terhubung! IP ESP32: '+res.staIp+' (atau linefollower.local) — masukkan di Dashboard Laptop!';
  else document.getElementById('wmsg').textContent='Belum terhubung, cek SSID/Password lalu coba lagi.';
}
loadCfg();
setInterval(async()=>{try{const d=await(await fetch('/api/status')).json();st=d;
  document.getElementById('md').textContent=d.mode;
  document.getElementById('ipinfo').textContent='AP: 192.168.4.1'+(d.staConnected?' | WiFi: '+d.staIp+' (linefollower.local)':'');
  for(let i=0;i<5;i++)document.getElementById('l'+i).className='sb'+(d.line[i]?' on':'');
  for(let i=0;i<3;i++)document.getElementById('f'+i).className='sb'+(d.flame[i]?' fire':'');
  document.getElementById('bfan').textContent='🌀 Kipas: '+(d.fan?'ON':'OFF');
  document.getElementById('blgt').textContent='💡 Lampu: '+(d.lights?'ON':'OFF');
}catch(e){}},300);
</script></body></html>
)rawliteral";

void handleRootMobile() {
  sendCORS();
  server.send_P(200, "text/html", MOBILE_HTML);
}

// ===== KALIBRASI VIA SERIAL (115200) — tetap dipertahankan =====
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '+')      cfg.rightGain += 0.02f;
    else if (c == '-') cfg.rightGain -= 0.02f;
    else if (c == ']') cfg.leftGain  += 0.02f;
    else if (c == '[') cfg.leftGain  -= 0.02f;
    else if (c == 's') { saveConfig(); Serial.println("Config saved to Flash"); continue; }
    else if (c == 't' && mode == MODE_IDLE) {
      mode = MODE_TEST_STRAIGHT;
      setMotor(cfg.baseSpeed, cfg.baseSpeed);
      testStraightEndMs = millis() + 2000;
      continue;
    }
    else if (c != 'p') continue;
    cfg.rightGain = constrain(cfg.rightGain, 0.5f, 1.5f);
    cfg.leftGain  = constrain(cfg.leftGain,  0.5f, 1.5f);
    Serial.printf("leftGain=%.2f rightGain=%.2f mode=%s\n", cfg.leftGain, cfg.rightGain, modeName(mode));
  }
}

// ===== TOMBOL PUSH FISIK (TETAP SEBAGAI MANUAL) =====
void handleButton() {
  static bool btnPrev = HIGH;
  static unsigned long lastChange = 0;
  bool cur = digitalRead(BTN);
  if (cur != btnPrev && millis() - lastChange > 40) {
    lastChange = millis();
    btnPrev = cur;
    if (cur == LOW) {
      if (mode == MODE_IDLE) {
        enterManualLine();
      } else {
        enterIdle(true);
      }
    }
  }
}

// ===== STEP: PEMADAMAN API (NON-BLOCKING) =====
// Memakai kombinasi sensor api onboard (L/C/R) + panduan 3 sisi kamera laptop (camL/camC/camR)
void stepExtinguish() {
  bool fL = flame(FLAME_L);
  bool fC = flame(FLAME_C);
  bool fR = flame(FLAME_R);
  bool fireOnboard = fL || fC || fR;
  bool fireCam = camAnyFlame();

  if (fireOnboard || fireCam) {
    extLastSeen = millis();
  }

  unsigned long elapsedExt = millis() - extStartMs;

  // 0a) Rem aktif singkat (pulsa mundur) saat api baru terdeteksi agar tidak meluncur/bablas
  if (elapsedExt < cfg.flameBrakeMs) {
    setMotor(-cfg.flameBrakePower, -cfg.flameBrakePower);
    setFan(false);
    return;
  }

  // 0b) Berhenti total terlebih dahulu setelah rem (flameStopMs)
  if (elapsedExt < cfg.flameBrakeMs + cfg.flameStopMs) {
    stopMotor();
    setFan(false);
    return;
  }

  if (fireOnboard || fireCam) {
    extSawFireAfterStop = true;
  }

  // Jika setelah berhenti tidak ada api sama sekali (hanya noise sesaat) -> langsung keluar tanpa nyalakan kipas!
  if (!extSawFireAfterStop) {
    setFan(false);
    stopMotor();
    setBlueLed(false);
    if (missionActive) {
      enterUTurn();
    } else {
      resetLineState();
      mode = MODE_MANUAL_LINE;
      if (extWasOnLine) { seenLine = true; lastDir = 0; }
    }
    return;
  }

  // 0c) Maju mendekat ke api jika flameApproachMs > 0 (dikalibrasi dari Dashboard)
  if (cfg.flameApproachMs > 0 && elapsedExt < cfg.flameBrakeMs + cfg.flameStopMs + cfg.flameApproachMs) {
    setMotor(cfg.flameApproachSpeed, cfg.flameApproachSpeed);
    setFan(true);
    return;
  }

  // Selesai jika sensor onboard DAN kamera laptop sama-sama tidak melihat api selama fanAfterMs
  if (millis() - extLastSeen >= cfg.fanAfterMs) {
    setFan(false);
    stopMotor();
    setBlueLed(false);

    // Setelah api benar-benar padam -> selalu putar balik (U-Turn) lalu kembali ke garis Start!
    missionActive = true;
    enterUTurn();
    return;
  }

  bool threeOnboard = fL && fC && fR;
  bool threeCam = camDataFresh() && camL && camC && camR;

  // 0d) Jika ke-3 api menyala bersamaan -> belok ke KANAN dulu untuk padamkan api kanan!
  if ((threeOnboard && fR) || (threeCam && !fC && !fL)) {
    extLastTurnDir = 1;
    setMotor(cfg.sweepSpeed, -cfg.sweepSpeed);
    setFan(true);
  }
  // 1) Jika < 3 api (atau api kanan sudah masuk ke sensor tengah) -> Prioritas TENGAH dulu
  else if (fC || (camDataFresh() && camC && !fL && !fR)) {
    extCentered = true;
    // Jika baru saja belok dari kiri/kanan ke tengah, lanjutkan putar tipis sesuai flameCenterHoldMs agar pas di pusat api
    if (extLastTurnDir != 0) {
      extNudgeUntilMs = millis() + cfg.flameCenterHoldMs;
      extLastTurnDir = 0;
    }
    if (millis() < extNudgeUntilMs) {
      // tetap lanjut belok tipis ke pusat api
    } else {
      stopMotor();
    }
    setFan(true);
  }
  // 2) Tengah sudah padam / tidak ada -> belok ke sensor api onboard (Kanan dulu, lalu Kiri)
  else if (fireOnboard) {
    if (fR) {
      extLastTurnDir = 1;
      setMotor(cfg.sweepSpeed, -cfg.sweepSpeed);
    } else if (fL) {
      extLastTurnDir = -1;
      setMotor(-cfg.sweepSpeed, cfg.sweepSpeed);
    } else {
      stopMotor();
    }
    setFan(true); // Selalu nyalakan kipas saat api terdeteksi (tidak perlu tunggu extCentered)
  }
  // 3) Panduan 3 sisi kamera laptop (jika sensor onboard belum kena): Kanan -> Kiri
  else if (fireCam) {
    extCentered = true;
    setFan(true);

    // Gerakan pulse-nudge lebih jauh (280ms putar / 420ms berhenti) agar belok ke api cukup jauh
    unsigned long phase = (millis() - extStartMs) % 700;
    if (camR && !camL) {
      if (phase < 280) setMotor(cfg.sweepSpeed, -cfg.sweepSpeed);
      else stopMotor();
    } else if (camL && !camR) {
      if (phase < 280) setMotor(-cfg.sweepSpeed, cfg.sweepSpeed);
      else stopMotor();
    } else {
      // Kiri & Kanan sama-sama masih menyala -> selesaikan Kanan dulu lalu sapu ke Kiri
      unsigned long sweepCycle = (millis() - extStartMs) % 1800;
      if (sweepCycle < 320)       setMotor(cfg.sweepSpeed, -cfg.sweepSpeed);
      else if (sweepCycle < 900)  stopMotor();
      else if (sweepCycle < 1220) setMotor(-cfg.sweepSpeed, cfg.sweepSpeed);
      else                        stopMotor();
    }
  } else {
    // Masa konfirmasi fanAfterMs setelah api baru padam -> tetap diam & tiup kipas
    stopMotor();
    setFan(true);
  }
}

// ===== STEP: PUTAR BALIK 180 DERAJAT (NON-BLOCKING) =====
void stepUTurn() {
  unsigned long elapsed = millis() - uturnStartMs;
  int sp = cfg.uturnSpeed;
  if (cfg.uturnDir >= 0) setMotor(sp, -sp);
  else                   setMotor(-sp, sp);

  bool centerHit = onLine(1) || onLine(2) || onLine(3);
  if ((elapsed >= cfg.uturnMinMs && centerHit) || elapsed >= cfg.uturnMaxMs) {
    stopMotor();
    if (missionActive) {
      enterAutoReturn();
    } else {
      // Selesai tes U-Turn manual
      enterIdle(true);
    }
  }
}

// ===== STEP: LINE FOLLOWER (MANUAL_LINE / AUTO_GO / AUTO_RETURN / FLAME_CAL) =====
void stepLineFollower() {
  // Mode Kalibrasi Api: jika ada api terdeteksi, langsung BERHENTI TOTAL tanpa menyalakan kipas
  if (mode == MODE_FLAME_CAL) {
    if (anyFlame()) {
      stopMotor();
      setFan(false);
      setBlueLed(true);
      return;
    } else {
      setBlueLed(false);
    }
  }

  // Cek api dengan debounce 40ms agar noise motor/PWM tidak memicu kipas palsu
  if (mode == MODE_MANUAL_LINE || mode == MODE_AUTO_GO) {
    if (anyFlame()) {
      if (flameDebounceSince == 0) flameDebounceSince = millis();
      if (millis() - flameDebounceSince >= 40) {
        enterExtinguish();
        return;
      }
    } else {
      flameDebounceSince = 0;
    }
  }

  // Baca 5 sensor garis
  int sum = 0, count = 0;
  for (int i = 0; i < 5; i++) {
    if (onLine(i)) { sum += weight[i]; count++; }
  }

  // 5 sensor kena hitam (00000): perempatan (+) -> lurus terus + kunci lurus 120ms agar tepi belakang tidak belok;
  // jika bertahan >= allBlackStopMs (garis finish/start/diangkat) -> berhenti total
  if (count == 5) {
    if (allBlackSince == 0) allBlackSince = millis();
    if (millis() - allBlackSince >= cfg.allBlackStopMs) {
      stopMotor();
      if (mode == MODE_AUTO_RETURN) {
        // Sampai di garis start!
        lastMissionDurationMs = millis() - missionStartMs;
        missionCompletedFlag = true;
        enterIdle(false);
        startBeep(3, 100, 80);
      } else {
        enterIdle(true);
      }
      return;
    }
    crossLockUntil = millis() + 120;
    lastDir = 0;
    lastError = 0;
    dTerm = 0;
    setMotor(cfg.baseSpeed, cfg.baseSpeed);
    return;
  }
  allBlackSince = 0;

  // Kunci lurus sesaat setelah melewati perempatan (+) agar sisi keluar perempatan tidak membelokkan robot
  if (millis() < crossLockUntil) {
    lastDir = 0;
    lastError = 0;
    dTerm = 0;
    setMotor(cfg.baseSpeed, cfg.baseSpeed);
    return;
  }

  // Garis tidak terbaca (ujung garis di Zona Henti atau Petak Start, atau celah putus-putus)
  if (count == 0) {
    if (!seenLine) {
      stopMotor();
      return;
    }
    if (lostTime == 0) lostTime = millis();
    unsigned long limit = (lastDir == 0) ? cfg.lostStraightMs : cfg.lostTurnMs;
    if (millis() - lostTime > limit) {
      stopMotor();
      if (mode == MODE_AUTO_RETURN) {
        // Ujung garis di Petak START -> misi selesai, berhenti standby!
        lastMissionDurationMs = millis() - missionStartMs;
        missionCompletedFlag = true;
        enterIdle(false);
        startBeep(3, 100, 80);
        return;
      } else {
        // AUTO_GO dan MANUAL_LINE sama persis: reset state dan tunggu garis
        // (pemadaman dipicu langsung oleh sensor api onboard saat sampai di zona api)
        resetLineState();
        return;
      }
    }
    // Terus belok ke arah garis terakhir terlihat, atau lurus di celah putus-putus
    if (lastDir < 0)      setMotor(-cfg.searchSpeed, cfg.searchSpeed);
    else if (lastDir > 0) setMotor(cfg.searchSpeed, -cfg.searchSpeed);
    else                  setMotor(cfg.baseSpeed, cfg.baseSpeed);
    return;
  }

  seenLine = true;
  lostTime = 0;

  float error = (float)sum / count;

  // 4 sensor kena hitam: tahan lurus 55ms untuk perempatan (+); jika >= 55ms = sudut siku/zigzag tajam
  if (count == 4) {
    if (fourSince == 0) fourSince = millis();
    if (millis() - fourSince < 55) {
      lastDir = (sum < 0) ? -1 : 1;
      lastError = 0;
      dTerm = 0;
      setMotor(cfg.baseSpeed, cfg.baseSpeed);
      return;
    }
    error = (sum < 0) ? -4.0f : 4.0f;
  } else {
    fourSince = 0;
  }

  // 3 sensor kena hitam di satu sisi (11100 / 00111): tahan lurus 40ms untuk perempatan (+),
  // jika bertahan >= 40ms berarti sudut siku/zigzag tajam -> belok penuh
  if (count == 3 && (onLine(0) != onLine(4))) {
    if (threeSince == 0) threeSince = millis();
    if (millis() - threeSince < 40) {
      lastDir = (sum < 0) ? -1 : 1;
      lastError = 0;
      dTerm = 0;
      setMotor(cfg.baseSpeed, cfg.baseSpeed);
      return;
    }
    error = onLine(0) ? -4.0f : 4.0f;
  } else {
    threeSince = 0;
  }

  // Update lastDir
  if (error < -0.1f) {
    lastDir = -1;
    straightSince = 0;
  } else if (error > 0.1f) {
    lastDir = 1;
    straightSince = 0;
  } else if (count == 1) {
    if (straightSince == 0) straightSince = millis();
    if (millis() - straightSince > 100) lastDir = 0;
  }

  // Kp adaptif
  float kpActive = (fabsf(error) >= 3.0f) ? cfg.KpSharp : ((fabsf(error) >= 2.0f) ? cfg.KpMid : cfg.Kp);
  dTerm = dTerm * 0.85f + (cfg.Kd * (error - lastError)) * 0.15f;
  float correction = kpActive * error + dTerm;
  lastError = error;

  // Kecepatan adaptif
  int speed = cfg.baseSpeed;
  if (fabsf(error) >= 3.0f)      speed = cfg.sharpSpeed;
  else if (fabsf(error) >= 2.0f) speed = cfg.midSpeed;

  setMotor(speed + (int)correction, speed - (int)correction);
}

// ===== MQTT CALLBACK & AUTO-DISCOVERY =====
void onMqttMessage(const String& topic, const String& payload) {
  if (topic == "lf/cmd/vision") {
    applyVisionJson(payload);
  } else if (topic == "lf/cmd/manual") {
    applyManualJson(payload);
  } else if (topic == "lf/cmd/mode") {
    String m;
    if (jsonGetString(payload, "mode", m)) {
      applyModeString(m);
    }
  } else if (topic == "lf/cmd/config") {
    applyConfigJson(payload, false);
  }
}

void handleMqttAndDiscovery() {
  // Cek UDP beacon dari Dashboard Laptop agar otomatis tahu IP broker jika berubah
  int pktSize = udpDiscovery.parsePacket();
  if (pktSize > 0) {
    char buf[64];
    int n = udpDiscovery.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      String msg(buf);
      if (msg.startsWith("LF_BROKER:")) {
        uint16_t p = (uint16_t)msg.substring(10).toInt();
        String senderIp = udpDiscovery.remoteIP().toString();
        if (p > 0 && (senderIp != mqttHost || p != mqttPort)) {
          mqttHost = senderIp;
          mqttPort = p;
          mqtt.disconnect();
          mqtt.setServer(mqttHost, mqttPort);
          Serial.printf("[MQTT] Broker ditemukan via UDP: %s:%u\n", mqttHost.c_str(), mqttPort);
        }
      }
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastWifiRetryMs = 0;
    if (staSsid.length() > 0 && millis() - lastWifiRetryMs >= 12000) {
      lastWifiRetryMs = millis();
      Serial.printf("[WiFi STA] Reconnecting ke '%s'...\n", staSsid.c_str());
      WiFi.begin(staSsid.c_str(), staPass.c_str());
    }
    return;
  }

  static bool mdnsStarted = false;
  if (!mdnsStarted) {
    mdnsStarted = true;
    MDNS.end();
    MDNS.begin("linefollower");
    Serial.printf("[WiFi STA] Terhubung! IP: %s\n", WiFi.localIP().toString().c_str());
  }

  unsigned long now = millis();
  if (!mqtt.connected()) {
    // Jangan blokir loop() saat tidak terhubung MQTT; coba sambung tiap 5 detik (timeout 150ms)
    if (now - lastMqttTryMs >= 5000) {
      lastMqttTryMs = now;
      mqtt.setServer(mqttHost, mqttPort);
      if (mqtt.connect("esp32-linefollower")) {
        Serial.printf("[MQTT] Terhubung ke %s:%u\n", mqttHost.c_str(), mqttPort);
        mqtt.subscribe("lf/cmd/vision");
        mqtt.subscribe("lf/cmd/manual");
        mqtt.subscribe("lf/cmd/mode");
        mqtt.subscribe("lf/cmd/config");
        publishConfigMqtt();
        publishStatusMqtt();
      }
    }
    return;
  }

  mqtt.loop();
  if (now - lastMqttPubMs >= 200) {
    lastMqttPubMs = now;
    publishStatusMqtt();
  }
}

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 5; i++) pinMode(LINE[i], INPUT);
  pinMode(FLAME_L, INPUT); pinMode(FLAME_C, INPUT); pinMode(FLAME_R, INPUT);
  int outs[] = {IN1, IN2, IN3, IN4, FAN_A, FAN_B, BUZZER,
                LED_BLUE1, LED_BLUE2, LED_WHITE, LED_RGB};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  setFan(false);
  pinMode(BTN, INPUT_PULLUP);

  ledcSetup(PWM_CH_A, 1000, 8);
  ledcAttachPin(ENA, PWM_CH_A);
  ledcSetup(PWM_CH_B, 1000, 8);
  ledcAttachPin(ENB, PWM_CH_B);
  ledcSetup(PWM_CH_FAN, 20000, 8);
  ledcAttachPin(FAN_B, PWM_CH_FAN);
  setFan(false);
  stopMotor();

  loadConfig();

  // Jalankan WiFi Dual Mode (AP + STA)
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(100);
  Serial.printf("\n[WiFi AP]  SSID: %s | PASS: %s | IP: %s\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  connectStaIfConfigured();
  udpDiscovery.begin(UDP_DISCOVERY_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setServer(mqttHost, mqttPort);

  // Daftarkan halaman kontrol HP & REST API endpoints
  server.on("/", HTTP_GET, handleRootMobile);
  server.on("/api/status", HTTP_GET, handleApiStatus);
  server.on("/api/status", HTTP_OPTIONS, handleOptions);
  server.on("/api/config", HTTP_GET, handleApiGetConfig);
  server.on("/api/config", HTTP_POST, handleApiPostConfig);
  server.on("/api/config", HTTP_OPTIONS, handleOptions);
  server.on("/api/config/reset", HTTP_POST, handleApiResetConfig);
  server.on("/api/config/reset", HTTP_OPTIONS, handleOptions);
  server.on("/api/vision", HTTP_POST, handleApiVision);
  server.on("/api/vision", HTTP_OPTIONS, handleOptions);
  server.on("/api/manual", HTTP_POST, handleApiManual);
  server.on("/api/manual", HTTP_OPTIONS, handleOptions);
  server.on("/api/mode", HTTP_POST, handleApiMode);
  server.on("/api/mode", HTTP_OPTIONS, handleOptions);
  server.on("/api/wifi", HTTP_POST, handleApiWifi);
  server.on("/api/wifi", HTTP_OPTIONS, handleOptions);
  server.onNotFound([]() {
    sendCORS();
    server.send(404, "application/json", "{\"error\":\"not found\"}");
  });
  server.begin();

  startBeep(1, 100, 50);
}

// ===== LOOP =====
void loop() {
  server.handleClient();
  handleMqttAndDiscovery();
  handleSerial();
  handleButton();
  updateBeep();

  switch (mode) {
    case MODE_IDLE:
      delay(2);
      break;

    case MODE_MANUAL_RC:
      // Safety watchdog: hentikan motor jika tidak ada perintah RC > 1500ms
      if ((curMotorL != 0 || curMotorR != 0) && (millis() - manualLastCmdMs > 1500)) {
        stopMotor();
      }
      delay(2);
      break;

    case MODE_TEST_STRAIGHT:
      if (millis() >= testStraightEndMs) {
        enterIdle(true);
      }
      delay(2);
      break;

    case MODE_MANUAL_LINE:
    case MODE_AUTO_GO:
    case MODE_AUTO_RETURN:
    case MODE_FLAME_CAL:
      stepLineFollower();
      delay(1);
      break;

    case MODE_EXTINGUISH:
      stepExtinguish();
      delay(5);
      break;

    case MODE_UTURN:
      stepUTurn();
      delay(2);
      break;
  }
}
