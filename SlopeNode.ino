// ============================================================================
//  SlopeNode v9 - ESP32 Soil Moisture + MPU6050 + GitHub Pages Push
//  Pushes telemetry to a GitHub repository via REST API.
//  The GitHub Pages site reads the raw data.json file.
// ============================================================================
#define USE_TFT 1

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WiFiManager.h>
#include <Wire.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <base64.h>
#include <math.h>

#if USE_TFT
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#endif

// ==========================================
// USER CONFIGURATION - EDIT THESE
// ==========================================
const char* GITHUB_TOKEN = 
const char* GITHUB_OWNER = "Jibsreal";
const char* GITHUB_REPO  = "slopenode-data";
const char* GITHUB_PATH  = "data.json";
const char* GITHUB_BRANCH = "main";
const uint32_t GITHUB_PUSH_INTERVAL_MS = 60000UL; // push every 60 s

// ==========================================
// 1. PINS & CONSTANTS
// ==========================================
constexpr uint8_t SOIL_PIN     = 34;
constexpr uint8_t LED_GREEN    = 25;
constexpr uint8_t LED_YELLOW   = 26;
constexpr uint8_t LED_RED      = 27;
constexpr uint8_t BUZZER_PIN   = 14;
constexpr uint8_t USER_BTN_PIN = 0;
constexpr uint8_t I2C_SDA      = 21;
constexpr uint8_t I2C_SCL      = 22;

constexpr int8_t GMT_CS  = -1;
constexpr int8_t GMT_DC  = 32;
constexpr int8_t GMT_RST = 33;
constexpr int8_t GMT_BL  = 4;

constexpr uint8_t LCD_COLS = 16;
constexpr uint8_t LCD_ROWS = 2;

constexpr char MDNS_HOST[] = "slopenode";
constexpr char AP_NAME[]   = "SlopeNode-AP";

constexpr int   NUM_SAMPLES = 8;
constexpr float EMA_ALPHA   = 0.2f;
constexpr float ACC_ALPHA   = 0.2f;
constexpr float RAD2DEG     = 180.0f / PI;

uint32_t sensorIntervalMs = 100;
uint32_t logIntervalMs    = 10000;
constexpr uint32_t IDLE_AFTER_MS = 900000;

constexpr uint32_t PRINT_INTERVAL_MS  = 1000;
constexpr uint32_t LCD_PAGE_MS        = 3500;
constexpr uint32_t LCD_REFRESH_MS     = 250;
constexpr uint32_t LCD_REDRAW_ALL_MS  = 30000;
constexpr uint32_t LCD_PROBE_MS       = 3000;
constexpr uint32_t BEEP_DANGER_MS     = 150;
constexpr bool     BEEP_ON_WARNING    = false;
constexpr uint32_t BEEP_WARNING_MS    = 500;

constexpr uint32_t WIFI_RETRY_MS    = 10000;
constexpr uint32_t AP_RETRY_MS      = 60000;
constexpr uint32_t MDNS_RETRY_MS    = 30000;
constexpr uint32_t PORTAL_TIMEOUT_S = 120;
constexpr uint32_t MPU_RETRY_MS     = 10000;
constexpr uint32_t BUTTON_LONG_MS   = 5000;

constexpr size_t MAX_LOG_BYTES = 256 * 1024;
static const char* LOG_PATH     = "/log.csv";
static const char* LOG_OLD_PATH = "/log_old.csv";
static const char* LOG_HEADER   = "uptime_s,raw_adc,moisture_pct,level,status,fault,tilt_deg,tilt_alert,temp_c,gyro_x,gyro_y,gyro_z,accel_mag,power_mode";

constexpr float WARN_ON   = 70.0f, WARN_OFF   = 65.0f;
constexpr float DANGER_ON = 85.0f, DANGER_OFF = 80.0f;
constexpr float TILT_WARN_DEG = 30.0f;
constexpr bool  TILT_ESCALATES_STATUS = true;

constexpr int FAULT_LOW_RAW      = 100;
constexpr int FAULT_HIGH_RAW     = 4090;
constexpr int FAULT_SAMPLE_COUNT = 30;

constexpr bool REQUIRE_SOIL = true;
constexpr bool REQUIRE_MPU  = true;
constexpr int  MAX_TEST_ATTEMPTS = 3;
constexpr bool ALLOW_DEGRADED_START = true;

// ==========================================
// 2. LCD DRIVER (HD44780 I2C)
// ==========================================
class Lcd1602 {
 public:
  bool begin(uint8_t address) {
    addr = address; ok = true;
    delay(50);
    expander(0x00); delay(10);
    write4(0x03); delay(5);
    write4(0x03); delay(5);
    write4(0x03); delayMicroseconds(300);
    write4(0x02); delayMicroseconds(300);
    command(0x28); command(0x08);
    clear(); command(0x06); command(0x0C);
    return ok;
  }
  void clear() { command(0x01); delay(3); }
  void printAt(uint8_t row, const char* text) {
    command(0x80 | (row ? 0x40 : 0x00));
    for (const char* p = text; *p; p++) send((uint8_t)*p, RS);
  }
  bool healthy() const { return ok; }
 private:
  static constexpr uint8_t RS = 0x01, EN = 0x04, BL = 0x08;
  uint8_t addr = 0x27; bool ok = false;
  void expander(uint8_t d) {
    Wire.beginTransmission(addr); Wire.write((uint8_t)(d | BL));
    if (Wire.endTransmission() != 0) ok = false;
  }
  void pulse(uint8_t d) { expander(d | EN); delayMicroseconds(2); expander(d & ~EN); delayMicroseconds(60); }
  void write4(uint8_t nibble, uint8_t rs = 0) { pulse((uint8_t)((nibble & 0x0F) << 4) | rs); }
  void send(uint8_t v, uint8_t rs) { write4(v >> 4, rs); write4(v & 0x0F, rs); }
  void command(uint8_t c) { send(c, 0); }
};

// ==========================================
// 3. STATE
// ==========================================
enum Status : uint8_t { ST_NORMAL, ST_WARNING, ST_DANGER };
const char* const STATUS_NAME[] = { "NORMAL", "WARNING", "DANGER" };
enum NetMode : uint8_t { NET_NONE, NET_STA, NET_AP };
enum LcdPage : uint8_t { PAGE_SENSOR, PAGE_MOTION, PAGE_POWER, PAGE_LINK_IP, PAGE_LINK_NAME, PAGE_COUNT };

Preferences preferences;
Lcd1602 lcdDev;
bool lcdReady = false;
uint8_t lcdAddr = 0;
bool lcdHintShown = false;
char lcdCache[LCD_ROWS][LCD_COLS + 1] = { "", "" };
uint8_t lcdPage = PAGE_SENSOR;
uint32_t lastLcdSwitch = 0, lastLcdDraw = 0, lastLcdFull = 0, lastLcdProbe = 0;

uint8_t mpuAddr = 0x68, mpuChipId = 0;
bool mpuInitialized = false, accInitialized = false;
uint8_t mpuFailCount = 0;
uint32_t lastMpuRetry = 0;

NetMode netMode = NET_NONE;
bool mdnsOk = false, savedCreds = false;
uint32_t lastWifiRetry = 0, lastMdnsTry = 0;

bool fsInitialized = false;
bool muted = false;
bool isIdleMode = false, forceIdle = false;
uint32_t lastActivityMs = 0;
float lastStableMoist = -10.0f;

int soilDryRaw = 3200, soilWetRaw = 1300;
float filteredRaw = 3200.0f;
int rawMoisture = 0;
float moisturePercent = 0.0f;
const char* moistureLevel = "Unknown";
Status systemStatus = ST_NORMAL;
bool soilFault = false, tiltAlert = false;
int faultCounter = 0;
uint32_t logRowCount = 0;

float mpuAccX = 0, mpuAccY = 0, mpuAccZ = 0, accelMag = 0;
float mpuGyroX = 0, mpuGyroY = 0, mpuGyroZ = 0;
float mpuPitch = 0, mpuRoll = 0, mpuTemp = 0, mpuTilt = 0;

uint32_t lastSensorRead = 0, lastBuzzerToggle = 0, lastPrint = 0, lastLogWrite = 0;
bool buzzerState = false;

uint32_t lastGithubPush = 0;
uint32_t githubOkCount = 0, githubFailCount = 0;

// ==========================================
// 4. TFT
// ==========================================
#if USE_TFT
constexpr uint16_t C_BG = 0xFFFF, C_BLACK = 0x0000, C_GRAY = 0x8410, C_DARK = 0xEF7D;
constexpr uint16_t C_GREEN = 0x03E0, C_YELLOW = 0xFD20, C_RED = 0xF800, C_CYAN = 0x051F;
Adafruit_ST7789 tft(GMT_CS, GMT_DC, GMT_RST);
bool tftReady = false, tftBooting = true, tftNeedStatic = true;
int tftHdrKey = -1, tftBarKey = -1;
uint32_t lastTftDraw = 0;
struct TftField { char text[26]; uint16_t color; };
TftField tfld[8];

void tftField(uint8_t id, int16_t x, int16_t y, uint8_t size, uint16_t fg, const char* s, uint8_t width) {
  char buf[26];
  snprintf(buf, sizeof(buf), "%-*s", (int)width, s);
  if (strcmp(buf, tfld[id].text) == 0 && fg == tfld[id].color) return;
  strcpy(tfld[id].text, buf); tfld[id].color = fg;
  tft.setTextSize(size); tft.setTextColor(fg, C_BG);
  tft.setCursor(x, y); tft.print(buf);
}
void tftInit() {
  if (GMT_BL >= 0) { pinMode(GMT_BL, OUTPUT); digitalWrite(GMT_BL, HIGH); }
  tft.init(240, 240, SPI_MODE3);
  tft.setRotation(0); tft.setTextWrap(false);
  tft.fillScreen(C_BG);
  tft.setTextSize(3); tft.setTextColor(C_GREEN, C_BG);
  tft.setCursor(8, 30); tft.print("SlopeNode");
  tft.setTextSize(1); tft.setTextColor(C_GRAY, C_BG);
  tft.setCursor(8, 64); tft.print("GitHub Push v9");
  tftReady = true;
  Serial.println(F("  [PASS] TFT initialized"));
}
void tftBootMsg(const char* a, const char* b) {
  if (!tftReady || !tftBooting) return;
  tft.fillRect(0, 90, 240, 70, C_BG);
  tft.setTextSize(2); tft.setTextColor(C_BLACK, C_BG);
  tft.setCursor(8, 100); tft.print(a);
  tft.setTextColor(C_CYAN, C_BG);
  tft.setCursor(8, 130); tft.print(b);
}
void tftFinishBoot() { tftBooting = false; tftNeedStatic = true; }
void tftDrawStatic() {
  tft.fillScreen(C_BG);
  tft.setTextSize(1); tft.setTextColor(C_GRAY, C_BG);
  tft.setCursor(8, 36);    tft.print("SOIL MOISTURE");
  tft.setCursor(8, 148);   tft.print("TILT (deg)");
  tft.setCursor(128, 148); tft.print("POWER (USB-C)");
  tft.drawFastHLine(0, 192, 240, C_DARK);
  memset(tfld, 0, sizeof(tfld));
  tftHdrKey = -1; tftBarKey = -1; tftNeedStatic = false;
}
void updateTft() {
  if (!tftReady || tftBooting) return;
  uint32_t now = millis();
  if (now - lastTftDraw < 400) return;
  lastTftDraw = now;
  if (tftNeedStatic) tftDrawStatic();
  char b[26];
  int hk = soilFault ? 3 : (int)systemStatus;
  if (hk != tftHdrKey) {
    tftHdrKey = hk;
    uint16_t col = (hk >= 2) ? C_RED : (hk == 1 ? C_YELLOW : C_GREEN);
    const char* txt = soilFault ? "FAULT" : STATUS_NAME[systemStatus];
    tft.fillRect(0, 0, 240, 30, col);
    tft.setTextSize(2); tft.setTextColor(C_BG, col);
    tft.setCursor(8, 8); tft.print("SlopeNode");
    tft.setCursor(240 - 8 - (int)strlen(txt) * 12, 8); tft.print(txt);
  }
  uint16_t mc = soilFault ? C_RED : (moisturePercent >= DANGER_ON ? C_RED : (moisturePercent >= WARN_ON ? C_YELLOW : C_GREEN));
  if (soilFault) snprintf(b, sizeof(b), "--.-%%"); else snprintf(b, sizeof(b), "%5.1f%%", moisturePercent);
  tftField(0, 8, 50, 5, mc, b, 6);
  snprintf(b, sizeof(b), "RAW %d", rawMoisture);
  tftField(1, 150, 36, 1, C_GRAY, b, 14);
  tftField(2, 8, 96, 2, mc, soilFault ? "SENSOR FAULT" : moistureLevel, 12);
  int bk = soilFault ? 9999 : ((int)moisturePercent) * 4 + (mc == C_RED ? 2 : (mc == C_YELLOW ? 1 : 0));
  if (bk != tftBarKey) {
    tftBarKey = bk;
    tft.fillRect(8, 122, 224, 14, C_DARK);
    int fw = soilFault ? 0 : (int)(224.0f * moisturePercent / 100.0f);
    if (fw > 0) tft.fillRect(8, 122, fw, 14, mc);
  }
  if (mpuInitialized) {
    snprintf(b, sizeof(b), "%4.1f", mpuTilt);
    tftField(3, 8, 160, 3, tiltAlert ? C_RED : C_GREEN, b, 5);
  } else tftField(3, 8, 160, 3, C_GRAY, " N/A", 5);
  tftField(4, 128, 160, 3, isIdleMode ? C_CYAN : C_GREEN, isIdleMode ? "IDLE" : "5V OK", 6);
  char l1[26] = "", l2[40] = ""; uint16_t c1 = C_CYAN;
  if (netMode == NET_STA && WiFi.status() == WL_CONNECTED) {
    snprintf(l1, sizeof(l1), "%s", WiFi.localIP().toString().c_str());
    snprintf(l2, sizeof(l2), "GitHub: %lu ok / %lu fail", (unsigned long)githubOkCount, (unsigned long)githubFailCount);
  } else if (netMode == NET_AP) {
    snprintf(l1, sizeof(l1), "AP:%s", AP_NAME);
    snprintf(l2, sizeof(l2), "Open %s", WiFi.softAPIP().toString().c_str());
    c1 = C_YELLOW;
  } else { snprintf(l1, sizeof(l1), "No network"); c1 = C_GRAY; }
  tftField(5, 8, 200, 2, c1, l1, 19);
  tftField(6, 8, 224, 1, C_GRAY, l2, 38);
}
#else
bool tftReady = false;
void tftInit() {}
void tftFinishBoot() {}
void updateTft() {}
void tftBootMsg(const char*, const char*) {}
#endif

// ==========================================
// 5. LCD HELPERS
// ==========================================
void lcdWriteLine(uint8_t row, const char* text) {
  if (!lcdReady || row >= LCD_ROWS) return;
  char buf[LCD_COLS + 1];
  snprintf(buf, sizeof(buf), "%-16.16s", text);
  if (strcmp(buf, lcdCache[row]) == 0) return;
  strcpy(lcdCache[row], buf);
  lcdDev.printAt(row, buf);
  if (!lcdDev.healthy()) { lcdReady = false; lastLcdProbe = millis(); }
}
void lcdShowBanner(const char* l1, const char* l2) {
  tftBootMsg(l1, l2); lcdWriteLine(0, l1); lcdWriteLine(1, l2);
}
uint8_t detectLcdAddress() {
  for (uint8_t a = 0x20; a <= 0x3F; a++) {
    if (a > 0x27 && a < 0x38) continue;
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) return a;
  }
  return 0;
}
bool lcdTryInit() {
  lastLcdProbe = millis();
  uint8_t a = detectLcdAddress();
  if (a == 0) {
    if (!lcdHintShown) { lcdHintShown = true; Serial.println(F("  [FAIL] No LCD found")); }
    return false;
  }
  if (!lcdDev.begin(a)) return false;
  lcdAddr = a; lcdReady = true;
  lcdCache[0][0] = lcdCache[1][0] = '\0';
  Serial.printf("  [PASS] LCD 1602 at 0x%02X\n", a);
  return true;
}
bool lcdPageAvailable(uint8_t p) {
  switch (p) {
    case PAGE_MOTION:    return mpuInitialized;
    case PAGE_LINK_NAME: return netMode == NET_STA && mdnsOk && WiFi.status() == WL_CONNECTED;
    default:             return true;
  }
}
void lcdAdvancePage() {
  for (uint8_t i = 0; i < PAGE_COUNT; i++) {
    lcdPage = (lcdPage + 1) % PAGE_COUNT;
    if (lcdPageAvailable(lcdPage)) break;
  }
  lastLcdSwitch = millis();
}
void updateLcd() {
  uint32_t now = millis();
  if (!lcdReady) { if (now - lastLcdProbe >= LCD_PROBE_MS) lcdTryInit(); return; }
  if (now - lastLcdDraw < LCD_REFRESH_MS) return;
  lastLcdDraw = now;
  if (now - lastLcdFull >= LCD_REDRAW_ALL_MS) { lastLcdFull = now; lcdCache[0][0] = lcdCache[1][0] = '\0'; }
  if (now - lastLcdSwitch >= LCD_PAGE_MS) lcdAdvancePage();
  if (!lcdPageAvailable(lcdPage)) lcdAdvancePage();
  char l0[24] = "", l1[24] = "";
  switch (lcdPage) {
    case PAGE_SENSOR:
      if (soilFault) { snprintf(l0, sizeof(l0), "SOIL SENSOR FAIL"); snprintf(l1, sizeof(l1), "Check ADC / wire"); }
      else {
        snprintf(l0, sizeof(l0), "Moist:%5.1f%% %.3s", moisturePercent, moistureLevel);
        const char* st = (systemStatus == ST_DANGER) ? "DNGR" : (systemStatus == ST_WARNING) ? "WARN" : "NORM";
        snprintf(l1, sizeof(l1), "%s%s R:%4d", st, tiltAlert ? " TLT" : "    ", rawMoisture);
      } break;
    case PAGE_MOTION:
      snprintf(l0, sizeof(l0), "P:%+4.0f R:%+4.0f", mpuPitch, mpuRoll);
      snprintf(l1, sizeof(l1), "Tilt:%3.0f T:%4.1fC", mpuTilt, mpuTemp); break;
    case PAGE_POWER:
      snprintf(l0, sizeof(l0), "Power: USB-C 5V");
      snprintf(l1, sizeof(l1), "Push: %lu ok", (unsigned long)githubOkCount); break;
    case PAGE_LINK_IP:
      if (netMode == NET_STA && WiFi.status() == WL_CONNECTED) {
        snprintf(l0, sizeof(l0), "IP:"); snprintf(l1, sizeof(l1), "%s", WiFi.localIP().toString().c_str());
      } else if (netMode == NET_AP) {
        snprintf(l0, sizeof(l0), "AP:%s", AP_NAME);
        snprintf(l1, sizeof(l1), "Open %s", WiFi.softAPIP().toString().c_str());
      } else snprintf(l0, sizeof(l0), "WiFi Reconnect.."); break;
    case PAGE_LINK_NAME:
      snprintf(l0, sizeof(l0), "GitHub fail:");
      snprintf(l1, sizeof(l1), "%lu", (unsigned long)githubFailCount); break;
  }
  lcdWriteLine(0, l0); lcdWriteLine(1, l1);
}

// ==========================================
// 6. SENSOR / MPU / LOGIC
// ==========================================
bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool mpuReadBytes(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, (uint8_t)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}
bool mpuReadFull(float& ax, float& ay, float& az, float& gx, float& gy, float& gz, float& tc) {
  uint8_t b[14];
  if (!mpuReadBytes(0x3B, b, 14)) return false;
  int16_t rx = (int16_t)((b[0] << 8) | b[1]);
  int16_t ry = (int16_t)((b[2] << 8) | b[3]);
  int16_t rz = (int16_t)((b[4] << 8) | b[5]);
  int16_t rt = (int16_t)((b[6] << 8) | b[7]);
  int16_t rgx = (int16_t)((b[8] << 8) | b[9]);
  int16_t rgy = (int16_t)((b[10] << 8) | b[11]);
  int16_t rgz = (int16_t)((b[12] << 8) | b[13]);
  const float kAcc = 9.80665f / 4096.0f;
  const float kGyro = 250.0f / 32768.0f;
  ax = rx * kAcc; ay = ry * kAcc; az = rz * kAcc;
  gx = rgx * kGyro; gy = rgy * kGyro; gz = rgz * kGyro;
  tc = (mpuChipId == 0x68) ? (rt / 340.0f + 36.53f) : (rt / 333.87f + 21.0f);
  return !(isnan(ax) || isnan(ay) || isnan(az) || isnan(tc));
}
bool initMpu(bool verbose) {
  uint8_t id = 0; bool found = false;
  const uint8_t addrs[2] = { 0x68, 0x69 };
  for (int i = 0; i < 2 && !found; i++) {
    mpuAddr = addrs[i]; found = mpuReadBytes(0x75, &id, 1);
  }
  if (!found) { mpuInitialized = false; if (verbose) Serial.println(F("  [FAIL] MPU not found")); return false; }
  mpuChipId = id;
  mpuWriteReg(0x6B, 0x00); delay(100);
  mpuWriteReg(0x1C, 0x10); mpuWriteReg(0x1B, 0x00); mpuWriteReg(0x1A, 0x04);
  if (id != 0x68) mpuWriteReg(0x1D, 0x04);
  delay(50);
  float ax, ay, az, gx, gy, gz, tc;
  if (!mpuReadFull(ax, ay, az, gx, gy, gz, tc)) { mpuInitialized = false; return false; }
  if (verbose) Serial.printf("  [PASS] MPU id=0x%02X\n", id);
  mpuInitialized = true; accInitialized = false; mpuFailCount = 0;
  return true;
}
bool testSoil() {
  long sum = 0;
  for (int i = 0; i < 20; i++) { sum += analogRead(SOIL_PIN); delay(10); }
  int avg = sum / 20;
  if (avg < FAULT_LOW_RAW || avg > FAULT_HIGH_RAW) { Serial.printf("  [FAIL] Soil out of range (%d)\n", avg); return false; }
  Serial.printf("  [PASS] Soil avg=%d\n", avg);
  return true;
}
bool runHardwareSelfTest() {
  Serial.println(F("\n========== SELF TEST =========="));
  bool soilOk = testSoil();
  bool mpuOk = initMpu(true);
  const uint8_t leds[3] = { LED_GREEN, LED_YELLOW, LED_RED };
  for (int i = 0; i < 3; i++) { digitalWrite(leds[i], HIGH); delay(150); digitalWrite(leds[i], LOW); }
  digitalWrite(BUZZER_PIN, HIGH); delay(80); digitalWrite(BUZZER_PIN, LOW);
  bool pass = (!REQUIRE_SOIL || soilOk) && (!REQUIRE_MPU || mpuOk);
  Serial.println(pass ? F("  HARDWARE OK") : F("  HARDWARE DEGRADED"));
  Serial.println(F("===============================\n"));
  return pass;
}
void readSoil() {
  long sum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) sum += analogRead(SOIL_PIN);
  float sample = (float)sum / NUM_SAMPLES;
  if (sample < FAULT_LOW_RAW || sample > FAULT_HIGH_RAW) { if (faultCounter < FAULT_SAMPLE_COUNT) faultCounter++; }
  else faultCounter = 0;
  soilFault = (faultCounter >= FAULT_SAMPLE_COUNT);
  filteredRaw = EMA_ALPHA * sample + (1.0f - EMA_ALPHA) * filteredRaw;
  rawMoisture = (int)(filteredRaw + 0.5f);
  if (soilDryRaw != soilWetRaw)
    moisturePercent = (float)(soilDryRaw - rawMoisture) * 100.0f / (float)(soilDryRaw - soilWetRaw);
  else moisturePercent = 0.0f;
  if (isnan(moisturePercent)) moisturePercent = 0.0f;
  moisturePercent = constrain(moisturePercent, 0.0f, 100.0f);
  if      (moisturePercent < 20.0f) moistureLevel = "Dry";
  else if (moisturePercent < 50.0f) moistureLevel = "Moist";
  else if (moisturePercent < 75.0f) moistureLevel = "Wet";
  else                              moistureLevel = "Saturated";
}
void readMpu() {
  uint32_t now = millis();
  if (!mpuInitialized) {
    tiltAlert = false;
    if (now - lastMpuRetry >= MPU_RETRY_MS) {
      lastMpuRetry = now;
      if (initMpu(false)) Serial.println(F("MPU recovered"));
    }
    return;
  }
  float ax, ay, az, gx, gy, gz, tc;
  if (!mpuReadFull(ax, ay, az, gx, gy, gz, tc)) {
    if (++mpuFailCount >= 20) { mpuInitialized = false; tiltAlert = false; lastMpuRetry = now; Serial.println(F("MPU lost")); }
    return;
  }
  mpuFailCount = 0;
  mpuTemp = tc; mpuGyroX = gx; mpuGyroY = gy; mpuGyroZ = gz;
  if (!accInitialized) { mpuAccX = ax; mpuAccY = ay; mpuAccZ = az; accInitialized = true; }
  else {
    mpuAccX = ACC_ALPHA * ax + (1.0f - ACC_ALPHA) * mpuAccX;
    mpuAccY = ACC_ALPHA * ay + (1.0f - ACC_ALPHA) * mpuAccY;
    mpuAccZ = ACC_ALPHA * az + (1.0f - ACC_ALPHA) * mpuAccZ;
  }
  accelMag = sqrtf(mpuAccX * mpuAccX + mpuAccY * mpuAccY + mpuAccZ * mpuAccZ);
  float horiz = sqrtf(mpuAccY * mpuAccY + mpuAccZ * mpuAccZ);
  mpuPitch = atan2f(-mpuAccX, horiz) * RAD2DEG;
  mpuRoll  = atan2f(mpuAccY, mpuAccZ) * RAD2DEG;
  mpuTilt  = atan2f(sqrtf(mpuAccX * mpuAccX + mpuAccY * mpuAccY), mpuAccZ) * RAD2DEG;
  tiltAlert = (!isnan(mpuTilt) && mpuTilt > TILT_WARN_DEG);
}
void analyzeCondition() {
  if (soilFault) { isIdleMode = false; sensorIntervalMs = 100; return; }
  switch (systemStatus) {
    case ST_NORMAL:
      if      (moisturePercent >= DANGER_ON) systemStatus = ST_DANGER;
      else if (moisturePercent >= WARN_ON)   systemStatus = ST_WARNING; break;
    case ST_WARNING:
      if      (moisturePercent >= DANGER_ON) systemStatus = ST_DANGER;
      else if (moisturePercent <  WARN_OFF)  systemStatus = ST_NORMAL; break;
    case ST_DANGER:
      if (moisturePercent < DANGER_OFF)
        systemStatus = (moisturePercent >= WARN_OFF) ? ST_WARNING : ST_NORMAL; break;
  }
  if (TILT_ESCALATES_STATUS && tiltAlert && systemStatus == ST_NORMAL) systemStatus = ST_WARNING;
  if (systemStatus != ST_NORMAL || tiltAlert || fabsf(moisturePercent - lastStableMoist) >= 1.5f) {
    lastStableMoist = moisturePercent; lastActivityMs = millis();
  }
  isIdleMode = forceIdle || ((millis() - lastActivityMs) >= IDLE_AFTER_MS);
  sensorIntervalMs = isIdleMode ? 1000 : 100;
  logIntervalMs    = isIdleMode ? 30000 : 10000;
}
void updateOutputs() {
  uint32_t now = millis();
  if (soilFault) {
    bool on = (now / 500) % 2 == 0;
    digitalWrite(LED_GREEN, on); digitalWrite(LED_YELLOW, on); digitalWrite(LED_RED, on);
    buzzerState = false; digitalWrite(BUZZER_PIN, LOW); return;
  }
  digitalWrite(LED_GREEN,  systemStatus == ST_NORMAL  ? HIGH : LOW);
  digitalWrite(LED_YELLOW, systemStatus == ST_WARNING ? HIGH : LOW);
  digitalWrite(LED_RED,    systemStatus == ST_DANGER  ? HIGH : LOW);
  uint32_t interval = 0;
  if (systemStatus == ST_DANGER) interval = BEEP_DANGER_MS;
  else if (systemStatus == ST_WARNING && BEEP_ON_WARNING) interval = BEEP_WARNING_MS;
  if (interval == 0 || muted) { buzzerState = false; digitalWrite(BUZZER_PIN, LOW); return; }
  if (now - lastBuzzerToggle >= interval) {
    lastBuzzerToggle = now; buzzerState = !buzzerState;
    digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
  }
}

// ==========================================
// 7. GITHUB PUSH
// ==========================================
String buildJsonPayload() {
  StaticJsonDocument<768> doc;
  doc["uptime"]   = millis() / 1000UL;
  doc["moisture"] = moisturePercent;
  doc["raw"]      = rawMoisture;
  doc["level"]    = moistureLevel;
  doc["status"]   = soilFault ? "FAULT" : STATUS_NAME[systemStatus];
  doc["fault"]    = soilFault;
  doc["dryCal"]   = soilDryRaw;
  doc["wetCal"]   = soilWetRaw;
  doc["warn"]     = WARN_ON;
  doc["danger"]   = DANGER_ON;
  doc["tilt"]     = mpuInitialized ? mpuTilt : 0.0f;
  doc["tiltAlert"]= (mpuInitialized && tiltAlert);
  doc["pitch"]    = mpuInitialized ? mpuPitch : 0.0f;
  doc["roll"]     = mpuInitialized ? mpuRoll : 0.0f;
  doc["accX"]     = mpuInitialized ? mpuAccX : 0.0f;
  doc["accY"]     = mpuInitialized ? mpuAccY : 0.0f;
  doc["accZ"]     = mpuInitialized ? mpuAccZ : 0.0f;
  doc["gyroX"]    = mpuInitialized ? mpuGyroX : 0.0f;
  doc["gyroY"]    = mpuInitialized ? mpuGyroY : 0.0f;
  doc["gyroZ"]    = mpuInitialized ? mpuGyroZ : 0.0f;
  doc["temp"]     = mpuInitialized ? mpuTemp : 0.0f;
  doc["mpuOk"]    = mpuInitialized;
  doc["isIdle"]   = isIdleMode;
  doc["rssi"]     = (netMode == NET_STA && WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  String out; serializeJson(doc, out);
  return out;
}

void sendDataToGitHub() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("GitHub push skipped: no WiFi"));
    githubFailCount++;
    return;
  }
  Serial.println(F("Pushing to GitHub..."));

  String jsonStr = buildJsonPayload();
  String b64 = base64::encode(jsonStr);

  String apiUrl = "https://api.github.com/repos/";
  apiUrl += GITHUB_OWNER; apiUrl += "/"; apiUrl += GITHUB_REPO;
  apiUrl += "/contents/"; apiUrl += GITHUB_PATH;

  WiFiClientSecure client;
  client.setInsecure(); // OK for demo; use GitHub CA cert for production

  // ----- Step 1: GET current SHA -----
  String sha = "";
  {
    HTTPClient http;
    http.begin(client, apiUrl);
    http.addHeader("Authorization", String("Bearer ") + GITHUB_TOKEN);
    http.addHeader("Accept", "application/vnd.github+json");
    http.addHeader("User-Agent", "SlopeNode-ESP32");
    int code = http.GET();
    if (code == 200) {
      String body = http.getString();
      StaticJsonDocument<1024> resp;
      if (!deserializeJson(resp, body)) sha = resp["sha"].as<String>();
    }
    http.end();
  }

  // ----- Step 2: PUT new content -----
  StaticJsonDocument<4096> putDoc;
  putDoc["message"] = "Update sensor data";
  putDoc["content"] = b64;
  putDoc["branch"]  = GITHUB_BRANCH;
  if (sha.length() > 0) putDoc["sha"] = sha;
  String putBody; serializeJson(putDoc, putBody);

  HTTPClient http;
  http.begin(client, apiUrl);
  http.addHeader("Authorization", String("Bearer ") + GITHUB_TOKEN);
  http.addHeader("Accept", "application/vnd.github+json");
  http.addHeader("Content-Type", "application/json");
  http.addHeader("User-Agent", "SlopeNode-ESP32");
  int code = http.PUT(putBody);
  http.end();

  if (code == 200 || code == 201) {
    githubOkCount++;
    Serial.printf("GitHub OK (http %d, total ok=%lu)\n", code, (unsigned long)githubOkCount);
  } else {
    githubFailCount++;
    Serial.printf("GitHub FAIL (http %d, total fail=%lu)\n", code, (unsigned long)githubFailCount);
  }
}

// ==========================================
// 8. NETWORK / STORAGE
// ==========================================
String getDeviceUrl() {
  if (netMode == NET_STA && WiFi.status() == WL_CONNECTED) return "http://" + WiFi.localIP().toString() + "/";
  if (netMode == NET_AP) return "http://" + WiFi.softAPIP().toString() + "/";
  return String("http://0.0.0.0/");
}
String getMdnsUrl() { return String("http://") + MDNS_HOST + ".local/"; }
void startMdns() { MDNS.end(); mdnsOk = MDNS.begin(MDNS_HOST); if (mdnsOk) MDNS.addService("http", "tcp", 80); lastMdnsTry = millis(); }
void startFallbackAp() { WiFi.mode(WIFI_AP_STA); WiFi.softAP(AP_NAME); netMode = NET_AP; mdnsOk = false; lastWifiRetry = millis(); }
void enterStaMode() {
  if (netMode == NET_AP) { WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); }
  netMode = NET_STA; startMdns();
}
void onPortalStart(WiFiManager*) {
  char l0[24], l1[24];
  snprintf(l0, sizeof(l0), "AP:%s", AP_NAME);
  snprintf(l1, sizeof(l1), "Open %s", WiFi.softAPIP().toString().c_str());
  lcdShowBanner(l0, l1);
}
void setupNetwork() {
  if (!lcdReady) lcdTryInit();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(MDNS_HOST);
  savedCreds = WiFi.SSID().length() > 0;
  lcdShowBanner("Connecting WiFi", savedCreds ? "Saved network..." : "No saved network");
  bool ok;
  {
    WiFiManager wm;
    wm.setConnectTimeout(15);
    wm.setConfigPortalTimeout(PORTAL_TIMEOUT_S);
    wm.setAPCallback(onPortalStart);
    ok = wm.autoConnect(AP_NAME);
  }
  if (ok && WiFi.status() == WL_CONNECTED) { netMode = NET_STA; startMdns(); }
  else startFallbackAp();
}
void manageNetwork() {
  uint32_t now = millis();
  bool connected = (WiFi.status() == WL_CONNECTED);
  static bool wasConnected = false;
  if (netMode == NET_STA) {
    if (!connected) {
      if (now - lastWifiRetry >= WIFI_RETRY_MS) { lastWifiRetry = now; WiFi.reconnect(); }
    } else if (!wasConnected || (!mdnsOk && now - lastMdnsTry >= MDNS_RETRY_MS)) startMdns();
  } else if (netMode == NET_AP) {
    if (connected) enterStaMode();
    else if (savedCreds && WiFi.softAPgetStationNum() == 0 && now - lastWifiRetry >= AP_RETRY_MS) {
      lastWifiRetry = now; WiFi.begin();
    }
  }
  wasConnected = connected;
}
void resetWifiAndRestart() {
  lcdShowBanner("Resetting WiFi", "Restarting...");
  WiFiManager wm; wm.resetSettings();
  WiFi.disconnect(true, true); delay(1000);
  ESP.restart();
}
void loadCalibration() {
  preferences.begin("soil_cfg", true);
  soilDryRaw = preferences.getInt("dry", 3200);
  soilWetRaw = preferences.getInt("wet", 1300);
  preferences.end();
  if (soilDryRaw - soilWetRaw < 100) { soilDryRaw = 3200; soilWetRaw = 1300; }
}
void initStorage() {
  fsInitialized = LittleFS.begin(true);
  if (fsInitialized && !LittleFS.exists(LOG_PATH)) {
    File f = LittleFS.open(LOG_PATH, FILE_WRITE);
    if (f) { f.println(LOG_HEADER); f.close(); }
  }
}
size_t fileSize(const char* path) {
  if (!fsInitialized || !LittleFS.exists(path)) return 0;
  File f = LittleFS.open(path, FILE_READ);
  if (!f) return 0;
  size_t sz = f.size(); f.close(); return sz;
}
void clearLogFile() {
  if (!fsInitialized) return;
  File f = LittleFS.open(LOG_PATH, FILE_WRITE);
  if (f) { f.println(LOG_HEADER); f.close(); }
  logRowCount = 0;
}
void writeLogRow() {
  if (!fsInitialized) return;
  if (fileSize(LOG_PATH) >= MAX_LOG_BYTES) {
    LittleFS.remove(LOG_OLD_PATH);
    LittleFS.rename(LOG_PATH, LOG_OLD_PATH);
    clearLogFile();
  }
  File f = LittleFS.open(LOG_PATH, FILE_APPEND);
  if (!f) return;
  f.printf("%lu,%d,%.1f,%s,%s,%d,%.1f,%d,%.1f,%.2f,%.2f,%.2f,%.2f,%s\n",
           (unsigned long)(millis() / 1000UL), rawMoisture, moisturePercent, moistureLevel,
           soilFault ? "FAULT" : STATUS_NAME[systemStatus], soilFault ? 1 : 0,
           mpuInitialized ? mpuTilt : 0.0f, tiltAlert ? 1 : 0,
           mpuInitialized ? mpuTemp : 0.0f,
           mpuInitialized ? mpuGyroX : 0.0f, mpuInitialized ? mpuGyroY : 0.0f, mpuInitialized ? mpuGyroZ : 0.0f,
           mpuInitialized ? accelMag : 0.0f, isIdleMode ? "IDLE" : "ACTIVE");
  f.close();
  logRowCount++;
}

// ==========================================
// 9. BUTTON / SERIAL
// ==========================================
void handleButton() {
  static bool prev = HIGH, longDone = false;
  static uint32_t pressedAt = 0;
  bool cur = digitalRead(USER_BTN_PIN);
  uint32_t now = millis();
  if (prev == HIGH && cur == LOW) { pressedAt = now; longDone = false; }
  else if (cur == LOW && !longDone && now - pressedAt >= BUTTON_LONG_MS) { longDone = true; resetWifiAndRestart(); }
  else if (prev == LOW && cur == HIGH && !longDone && now - pressedAt >= 50) lcdAdvancePage();
  prev = cur;
}
void handleSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'm': case 'M': muted = !muted; Serial.printf("Buzzer %s\n", muted ? "MUTED" : "ENABLED"); break;
      case 'c': case 'C': clearLogFile(); Serial.println(F("Log cleared")); break;
      case 'i': case 'I': Serial.printf("IP=%s  GitHub OK=%lu FAIL=%lu\n", WiFi.localIP().toString().c_str(), (unsigned long)githubOkCount, (unsigned long)githubFailCount); break;
      case 'p': case 'P': forceIdle = !forceIdle; analyzeCondition(); Serial.printf("Idle: %s\n", isIdleMode ? "ON" : "OFF"); break;
      case 'g': case 'G': sendDataToGitHub(); break;
      case 'w': case 'W': resetWifiAndRestart(); break;
      default: break;
    }
  }
}

// ==========================================
// 10. SETUP / LOOP
// ==========================================
void i2cBusRecover() {
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT);
  digitalWrite(I2C_SCL, HIGH);
  for (int i = 0; i < 9 && digitalRead(I2C_SDA) == LOW; i++) {
    digitalWrite(I2C_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
  }
  pinMode(I2C_SDA, OUTPUT);
  digitalWrite(I2C_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(I2C_SDA, HIGH); delayMicroseconds(10);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(F("\n=== SlopeNode v9 (GitHub Push) ==="));

  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(USER_BTN_PIN, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(SOIL_PIN, ADC_11db);

  i2cBusRecover();
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  delay(200);
  lcdTryInit();
  tftInit();

  int attempt = 0; bool pass = false;
  while (!pass) {
    attempt++;
    lcdShowBanner("Self-test run", attempt == 1 ? "Checking I2C/ADC" : "Retrying...");
    pass = runHardwareSelfTest();
    if (pass) break;
    if (ALLOW_DEGRADED_START && attempt >= MAX_TEST_ATTEMPTS) {
      lcdShowBanner("DEGRADED MODE", "Some parts off");
      delay(1000); break;
    }
    lcdShowBanner("Self-test FAIL", "Check wiring...");
    delay(3000);
  }

  loadCalibration();
  initStorage();
  int initRaw = analogRead(SOIL_PIN);
  filteredRaw = (initRaw >= 0 && initRaw <= 4095) ? (float)initRaw : (float)soilDryRaw;
  lastActivityMs = millis();

  setupNetwork();
  tftFinishBoot();

  Serial.printf("Dashboard URL (local only): %s\n", getDeviceUrl().c_str());
  Serial.println(F("GitHub push will start after first sensor read."));
}

void loop() {
  manageNetwork();
  uint32_t now = millis();

  if (now - lastSensorRead >= sensorIntervalMs) {
    lastSensorRead = now;
    readSoil();
    readMpu();
    analyzeCondition();
  }

  updateOutputs();
  updateLcd();
  updateTft();

  if (now - lastLogWrite >= logIntervalMs) {
    lastLogWrite = now;
    writeLogRow();
  }

  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;
    Serial.printf("Soil=%.1f%% [%s] Tilt=%.1fdeg Mode=%s GitHub ok=%lu fail=%lu\n",
                  moisturePercent, soilFault ? "FAULT" : STATUS_NAME[systemStatus],
                  mpuTilt, isIdleMode ? "IDLE" : "ACTIVE",
                  (unsigned long)githubOkCount, (unsigned long)githubFailCount);
  }

  // Scheduled GitHub push
  if (now - lastGithubPush >= GITHUB_PUSH_INTERVAL_MS) {
    lastGithubPush = now;
    sendDataToGitHub();
  }

  handleButton();
  handleSerialCommands();
}
