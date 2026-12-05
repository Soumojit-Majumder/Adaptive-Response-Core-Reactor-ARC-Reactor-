/*
  ARC_Reactor_MK1 - ESP32-C3 Super Mini telemetry dashboard.
  AD8232 ECG + BPM, MPU6050 steps + body orientation, touch on/off, blue LED.
  No extra libraries.

  Arduino IDE: board "ESP32C3 Dev Module", USB CDC On Boot = Enabled.
  Keep this file in a folder with the same name (ARC_Reactor_MK1).
  Home Wi-Fi: copy secrets.example.h to secrets.h and fill in your Wi-Fi name + password.

  Wiring
    AD8232 : 3.3V->3V3  GND->GND  OUTPUT->GPIO3  LO+->GPIO6  LO-->GPIO7  SDN->3V3
    MPU6050: VCC->3V3   GND->GND  SDA->GPIO4     SCL->GPIO5  AD0->GND
    TTP223 touch module: VCC->3V3  GND->GND  I/O->GPIO1
    Blue pixel LED (WS2812 / NeoPixel): VCC->5V, GND->GND, DIN->330 ohm->GPIO10
    Battery voltage divider (optional): BAT+ -> 10k -> GPIO0 (ADC1_CH0) -> 4.7k -> GND (0-4.2V -> 0-1.34V)
    Charging detect (optional): charger 5V/STAT -> GPIO20 (HIGH=charging; set CHARGE_ACTIVE_HIGH=false for active-LOW CHRG)
    Power sensor (optional): INA219 on I2C SDA->GPIO4, SCL->GPIO5 (addr 0x40)

  Touch pad: double tap = system ON (blue LED lights).
             double tap again = LED off + deep sleep. Double tap to wake.
  Power-up / reset starts the system ON (START_ON_POWER_UP below).

  Hobby prototype, NOT a medical device. Run from a battery / power bank
  while electrodes are on you.
*/
#include <WiFi.h>
#include <esp_http_server.h>
#include <esp_sleep.h>
#include <esp_idf_version.h>
#include <esp_timer.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// ---------------- settings ----------------
// Home Wi-Fi and hotspot login live in secrets.h (copy secrets.example.h, fill it in; git-ignored).
// Without that file the board makes its own hotspot with the default login below.
#if __has_include("secrets.h")
  #include "secrets.h"                 // defines WIFI_SSID, WIFI_PASS, AP_SSID, AP_PASS
#else
  const char* WIFI_SSID = "";          // empty = make our own hotspot
  const char* WIFI_PASS = "";
  const char* AP_SSID   = "ARC-Reactor-MK-I";
  const char* AP_PASS   = "arc12345";  // minimum 8 characters
#endif

constexpr int   PIN_OUT = 3, PIN_LOP = 6, PIN_LON = 7;   // AD8232
constexpr int   PIN_SDA = 4, PIN_SCL = 5;                // MPU6050
constexpr int   PIN_TOUCH = 1;         // must be GPIO0..5 to wake from deep sleep
constexpr int   PIN_LED = 10;          // DIN of the blue pixel LED (WS2812 / NeoPixel)
// Battery & power (ESP32-C3 Super Mini safe pins; avoids strapping pins and ADC2)
constexpr int     PIN_BAT_ADC = 0;         // ADC1_CH0 (GPIO0) for battery voltage divider
constexpr int     PIN_CHARGE_DETECT = 20;  // GPIO20 (U0RXD, free with USB CDC) for charge detect
constexpr bool    CHARGE_ACTIVE_HIGH = true; // false if wired to active-LOW open-drain CHRG pin (uses INPUT_PULLUP)
constexpr float   BAT_R1_KOHM = 10.0f;     // upper divider resistor BAT+ -> GPIO0
constexpr float   BAT_R2_KOHM = 4.7f;      // lower divider resistor GPIO0 -> GND
constexpr uint8_t INA219_ADDR = 0x40;      // optional I2C shunt current/power monitor
constexpr uint8_t LED_BLUE = 255;       // pixel brightness 0..255 (255 is blinding)
// Core 3.x calls it rgbLedWrite, core 2.x calls it neopixelWrite.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define LED_SET(r, g, b) rgbLedWrite(PIN_LED, r, g, b)
#else
  #define LED_SET(r, g, b) neopixelWrite(PIN_LED, r, g, b)
#endif
constexpr int   MPU_ADDR = 0x68;       // 0x69 if AD0 is wired to 3V3
constexpr float FS       = 250.0f;     // ECG samples/s (task period = 4 ms)
constexpr float MAINS_HZ = 50.0f;      // India = 50

constexpr bool     START_ON_POWER_UP = true;   // false: after power-up wait for a double tap
constexpr uint32_t DOUBLE_TAP_MS  = 700;       // max time between the two taps
constexpr uint32_t WAKE_WINDOW_MS = 1500;      // after wake, time allowed for the 2nd tap

constexpr float STEP_THRESH_G = 0.06f; // step sensitivity: lower = more sensitive
constexpr float STEP_REARM_G  = 0.025f;
constexpr float POSE_AXIS_MIN = 0.70f; // how close to an axis counts as that pose (~45 deg)

// ---------------- shared data ----------------
constexpr int BUF = 1024;
int16_t buf[BUF];                      // filtered ECG, 0.1 mV-at-pin units
volatile uint32_t head = 0;            // total ECG samples written
volatile int  bpm = 0;
volatile float fsMeas = 250.0f;        // measured ECG sample rate (Hz), shown on the dashboard
volatile bool leadsOff = true;

enum Pose : uint8_t { P_UNKNOWN, P_UPRIGHT, P_BACK, P_STOMACH, P_UPSIDE, P_SIDE, P_TILT };
volatile bool     imuOk = false;
volatile uint32_t steps = 0;
volatile uint8_t  pose = P_UNKNOWN;
volatile bool     walking = false;
volatile float    gx = 0, gy = 1, gz = 0;   // gravity direction (unit vector, sensor axes)
volatile int      pitchDeg = 0, rollDeg = 0;
volatile bool     sleeping = false;

RTC_DATA_ATTR uint32_t stepsRtc = 0;        // survives deep sleep
RTC_DATA_ATTR float batV_prev = 0.0f;       // previous battery voltage (survives deep sleep)
bool imuStarted = false;
uint32_t activatedAt = 0;
// Battery & power state
volatile float batV = 0.0f;                 // current battery voltage (V)
volatile float batPct = -1.0f;              // estimated battery percentage (0-100, -1 if no voltage sensor)
volatile bool  charging = false;            // true when external 5V charger is active
volatile float batPowerW = 0.0f;            // power consumption (W)
volatile float batCurrentMa = 0.0f;         // current draw (mA)
volatile bool  batAdcPresent = false;       // true when voltage divider is detected on GPIO0
volatile bool  inaOk = false;               // true when INA219 is detected on I2C 0x40
volatile uint32_t lastHttpActivityMs = 0;   // tracks active dashboard streaming for power estimate
bool ledActive = false;
httpd_handle_t web = nullptr;
Preferences prefs;
void sampleBatteryAdc();
void inaSample();

// ---------------- small vector helpers ----------------
struct V3 { float x, y, z; };
static inline float v_dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 v_cross(V3 a, V3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static inline V3 v_sub(V3 a, V3 b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static inline V3 v_add(V3 a, V3 b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static inline V3 v_scale(V3 a, float k) { return { a.x * k, a.y * k, a.z * k }; }
static V3 v_unit(V3 a) {
  float n = sqrtf(v_dot(a, a));
  return n < 1e-6f ? V3{0, 1, 0} : v_scale(a, 1.0f / n);
}

// ---------------- orientation calibration ----------------
// U = body "up" (head direction), F = body "front" (out of the chest), both in sensor axes.
struct Cal { V3 U, F; uint32_t flags; };           // flags: bit0 = UP set, bit1 = FRONT set
Cal cal = { {0, 1, 0}, {0, 0, 1}, 0 };             // defaults: Y toward head, Z out of chest
V3 bU = {0, 1, 0}, bF = {0, 0, 1}, bS = {1, 0, 0}; // orthonormal body basis

void rebuildBasis() {
  V3 u = v_unit(cal.U);
  V3 f = v_sub(cal.F, v_scale(u, v_dot(cal.F, u)));
  if (v_dot(f, f) < 0.09f) {                       // FRONT ~ parallel to UP: pick any perpendicular
    V3 alt = fabsf(u.x) < 0.9f ? V3{1, 0, 0} : V3{0, 0, 1};
    f = v_sub(alt, v_scale(u, v_dot(alt, u)));
  }
  bU = u; bF = v_unit(f); bS = v_cross(bU, bF);
}
void loadCal() {
  prefs.begin("imu", false);
  if (prefs.getBytesLength("cal") == sizeof(Cal)) prefs.getBytes("cal", &cal, sizeof(Cal));
  prefs.end();
  rebuildBasis();
}
void saveCal() {
  prefs.begin("imu", false);
  prefs.putBytes("cal", &cal, sizeof(Cal));
  prefs.end();
}
uint8_t classify(V3 g) {
  float u = v_dot(g, bU), f = v_dot(g, bF), s = v_dot(g, bS);
  if (u >  POSE_AXIS_MIN) return P_UPRIGHT;
  if (u < -POSE_AXIS_MIN) return P_UPSIDE;
  if (f >  POSE_AXIS_MIN) return P_BACK;
  if (f < -POSE_AXIS_MIN) return P_STOMACH;
  if (fabsf(s) > POSE_AXIS_MIN) return P_SIDE;
  return P_TILT;
}

// ---------------- 50 Hz notch ----------------
struct Notch {
  float b0, b1, b2, a1, a2, x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  void init(float f, float q) {
    float w = 2 * PI * f / FS, c = cosf(w), al = sinf(w) / (2 * q), a0 = 1 + al;
    b0 = 1 / a0; b1 = -2 * c / a0; b2 = 1 / a0; a1 = -2 * c / a0; a2 = (1 - al) / a0;
  }
  void prime(float x) { x1 = x2 = y1 = y2 = x; }   // start at steady state, no transient
  float run(float x) {
    float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x; y2 = y1; y1 = y;
    return y;
  }
} notch;

// ---------------- ECG sampling + heart-rate task ----------------
// median of 5: removes 1-2 sample spikes (Wi-Fi bursts, loose contact) but keeps the QRS shape
static inline float med5(float a, float b, float c, float d, float e) {
  float v[5] = {a, b, c, d, e};
  for (int i = 1; i < 5; i++) {
    float k = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
    v[j + 1] = k;
  }
  return v[2];
}
static uint32_t medianU(const uint32_t* a, uint32_t n) {   // n <= 7
  uint32_t v[7];
  for (uint32_t i = 0; i < n; i++) v[i] = a[i];
  for (uint32_t i = 1; i < n; i++) {
    uint32_t k = v[i]; int j = (int)i - 1;
    while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
    v[j + 1] = k;
  }
  return v[n / 2];
}

void sampler(void*) {
  TickType_t t = xTaskGetTickCount();
  bool primed = false, above = false;
  float dc = 0, sm = 0, prev = 0, ie = 0, pk = 0, rw[5] = {0};
  uint32_t n = 0, lastBeatN = 0, rr[7] = {0}, rn = 0, ri = 0, fsCount = 0;
  uint64_t lastBeatUs = 0, fsT0 = esp_timer_get_time();
  int wi = 0;

  for (;;) {
    vTaskDelayUntil(&t, pdMS_TO_TICKS(4));          // 4 ms = 250 Hz

    if (++fsCount >= 250) {                         // measure the real sample rate
      uint64_t nu = esp_timer_get_time();
      fsMeas = 250.0f * 1e6f / (float)(nu - fsT0);
      fsT0 = nu; fsCount = 0;
      sampleBatteryAdc();                           // read battery ADC on same task to avoid ADC1 contention
    }

    if (digitalRead(PIN_LOP) || digitalRead(PIN_LON)) {   // electrode off
      leadsOff = true; bpm = 0; primed = false; above = false;
      pk = ie = 0; lastBeatUs = 0; lastBeatN = 0; rn = ri = 0;
      buf[head % BUF] = 0; head = head + 1;
      continue;
    }
    leadsOff = false;

    uint32_t s = 0;
    for (int i = 0; i < 4; i++) s += analogReadMilliVolts(PIN_OUT);  // 4x average
    float x = s / 4.0f;                                              // mV at the pin
    if (!primed) {
      for (int i = 0; i < 5; i++) rw[i] = x;
      notch.prime(x); dc = x; sm = prev = ie = 0; primed = true;
    }
    rw[wi] = x; wi = (wi + 1) % 5;
    float xm = med5(rw[0], rw[1], rw[2], rw[3], rw[4]);              // spike filter

    float f  = notch.run(xm);                // remove mains hum
    dc += (f - dc) * 0.005f;                 // slow baseline tracker
    float hp = f - dc;                       // baseline-free ECG

    int v = (int)(hp * 10.0f);
    buf[head % BUF] = (int16_t)constrain(v, -32000, 32000);
    head = head + 1;

    // Heart rate: QRS is the steepest part of the ECG, T waves are slow.
    sm += (hp - sm) * 0.35f;                 // light smoothing
    float d = sm - prev; prev = sm;
    ie += (d * d - ie) * 0.1f;               // slope energy
    ++n;
    pk = fmaxf(ie, pk * 0.998f);
    float th = fmaxf(0.4f * pk, 6.0f);
    if (ie < 0.5f * th) above = false;
    if (!above && ie > th && n - lastBeatN > 75) {      // 0.3 s refractory
      above = true;
      uint64_t nowUs = esp_timer_get_time();
      if (!lastBeatUs) { lastBeatUs = nowUs; lastBeatN = n; }
      else {
        uint32_t dd = (uint32_t)(nowUs - lastBeatUs);   // microseconds since the last beat
        if (rn >= 3 && dd < 0.6f * medianU(rr, rn)) {
          // too early for this rhythm: a leftover spike or a T wave, not a new beat
        } else {
          if (dd <= 1500000) { rr[ri] = dd; ri = (ri + 1) % 7; if (rn < 7) rn++; }
          else rn = ri = 0;                             // slower than 40 bpm: missed beat, start over
          lastBeatUs = nowUs; lastBeatN = n;
          if (rn >= 4) {                                // needs 4 intervals before showing a number
            uint32_t m = medianU(rr, rn), lo = rr[0], hi = rr[0];
            for (uint32_t i = 1; i < rn; i++) { if (rr[i] < lo) lo = rr[i]; if (rr[i] > hi) hi = rr[i]; }
            // uneven rhythm = unreliable signal: show "--" instead of a wrong number
            bpm = (hi - lo <= 0.4f * m) ? (int)(60e6f / m + 0.5f) : 0;
          } else bpm = 0;
        }
      }
    }
    if (lastBeatUs && esp_timer_get_time() - lastBeatUs > 3000000) { bpm = 0; rn = ri = 0; }
  }
}

// ---------------- MPU6050 ----------------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool mpuReadBytes(uint8_t reg, uint8_t* out, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (int)n, 1) != n) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}
bool imuInit() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  uint8_t who = 0;
  if (!mpuReadBytes(0x75, &who, 1)) return false;
  Serial.printf("MPU WHO_AM_I = 0x%02X (0x68 on a genuine MPU6050)\n", who);
  bool ok = mpuWrite(0x6B, 0x00)      // wake up
         && mpuWrite(0x1A, 0x03)      // low-pass ~44 Hz
         && mpuWrite(0x1C, 0x08);     // +-4 g  (8192 LSB per g)
  delay(100);
  return ok;
}

// 50 Hz: gravity direction -> posture, acceleration bumps -> steps.
void imuTask(void*) {
  TickType_t t = xTaskGetTickCount();
  V3 gl = {0, 1, 0};
  float mavg = 1.0f, ds = 0;
  bool armed = true, first = true;
  uint32_t lastStep = 0, seq = 0, candN = 0;
  uint8_t cand = P_UNKNOWN, inaDiv = 0;

  for (;;) {
    vTaskDelayUntil(&t, pdMS_TO_TICKS(20));            // 20 ms = 50 Hz
    if (sleeping) continue;                            // going to deep sleep: leave I2C alone
    uint8_t b[6];
    if (!mpuReadBytes(0x3B, b, 6)) { imuOk = false; continue; }
    imuOk = true;
    V3 a = { (int16_t)((b[0] << 8) | b[1]) / 8192.0f,
             (int16_t)((b[2] << 8) | b[3]) / 8192.0f,
             (int16_t)((b[4] << 8) | b[5]) / 8192.0f };      // in g
    if (first) { gl = a; first = false; }
    gl = v_add(gl, v_scale(v_sub(a, gl), 0.1f));             // slow average = gravity
    V3 gu = v_unit(gl);
    gx = gu.x; gy = gu.y; gz = gu.z;

    float u = v_dot(gu, bU), f = v_dot(gu, bF), s = v_dot(gu, bS);
    pitchDeg = (int)lroundf(atan2f(f, u) * 57.2958f);        // + = leaning back
    rollDeg  = (int)lroundf(atan2f(s, u) * 57.2958f);

    // Posture: must stay the same for ~0.8 s before the display changes.
    uint8_t p = classify(gu);
    if (p == cand) { if (candN < 1000) candN++; } else { cand = p; candN = 1; }
    if (candN >= 40) pose = cand;

    // Steps: bumps in total acceleration. Needs 5 steps in a row to start
    // counting, so fidgeting and arm waves do not add steps.
    float m = sqrtf(v_dot(a, a));
    mavg += (m - mavg) * 0.02f;
    ds += ((m - mavg) - ds) * 0.35f;
    uint32_t now = millis();
    if (ds < STEP_REARM_G) armed = true;
    if (armed && ds > STEP_THRESH_G && now - lastStep > 250) {
      armed = false;
      if (now - lastStep > 1500) seq = 0;
      seq++; lastStep = now;
      if (seq == 5) steps = steps + 5; else if (seq > 5) steps = steps + 1;
    }
    walking = (seq >= 5) && (now - lastStep < 2000);
    if (inaOk && ++inaDiv >= 50) { inaDiv = 0; inaSample(); }
  }
}

// ---------------- battery, charging & power telemetry ----------------
// Typical 3.7V Li-ion OCV / light-load curve: {voltage, percent}
static float voltageToPct(float v) {
  static const float pts[][2] = {
    {4.20f, 100.0f}, {4.12f, 92.0f}, {4.05f, 84.0f}, {3.98f, 75.0f},
    {3.90f, 62.0f},  {3.82f, 48.0f}, {3.75f, 34.0f}, {3.68f, 20.0f},
    {3.60f, 10.0f},  {3.45f, 3.0f},  {3.25f, 0.0f}
  };
  if (v >= pts[0][0]) return 100.0f;
  constexpr int N = sizeof(pts) / sizeof(pts[0]);
  if (v <= pts[N - 1][0]) return 0.0f;
  for (int i = 0; i < N - 1; i++) {
    if (v >= pts[i + 1][0]) {
      float t = (v - pts[i + 1][0]) / (pts[i][0] - pts[i + 1][0]);
      return pts[i + 1][1] + t * (pts[i][1] - pts[i + 1][1]);
    }
  }
  return 0.0f;
}

static bool inaWrite16(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

static bool inaRead16(uint8_t reg, uint16_t& out) {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)INA219_ADDR, 2, 1) != 2) return false;
  out = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}

void inaSample() {
  uint16_t rawBus = 0, rawShunt = 0;
  if (!inaRead16(0x02, rawBus) || !inaRead16(0x01, rawShunt)) return;
  float busV = ((rawBus >> 3) * 4) * 0.001f;
  float shuntMv = ((int16_t)rawShunt) * 0.01f;
  float ma = fabsf(shuntMv / 0.1f);         // standard 0.1 ohm shunt on INA219 breakout
  batCurrentMa = ma;
  batPowerW = busV * ma * 0.001f;
  if (!batAdcPresent && busV >= 2.60f && busV <= 4.45f) {
    float cur = batV;
    batV = (cur > 2.5f) ? (cur + (busV - cur) * 0.25f) : busV;
    batPct = voltageToPct(charging ? (batV - 0.08f) : batV);
  }
}

void sampleBatteryAdc() {
  if (!batAdcPresent) return;
  uint32_t sum = 0, lo = 5000, hi = 0;
  for (int i = 0; i < 4; i++) {
    uint32_t mv = analogReadMilliVolts(PIN_BAT_ADC);
    sum += mv;
    if (mv < lo) lo = mv;
    if (mv > hi) hi = mv;
  }
  float avgMv = sum / 4.0f;
  float v = (avgMv / 1000.0f) * ((BAT_R1_KOHM + BAT_R2_KOHM) / BAT_R2_KOHM);
  if (v < 2.40f || v > 4.60f || (hi - lo) > 180) return;
  float cur = batV;
  batV = (cur > 2.40f) ? (cur + (v - cur) * 0.20f) : v;
  batPct = voltageToPct(charging ? (batV - 0.08f) : batV);
}

void updatePowerTelemetry() {
  bool chg = CHARGE_ACTIVE_HIGH ? (digitalRead(PIN_CHARGE_DETECT) == HIGH)
                                : (digitalRead(PIN_CHARGE_DETECT) == LOW);
  charging = chg;
  if (inaOk) return;                        // INA219 provides live measured current & watts

  // Subsystem power model at 5V input when no INA219 shunt is attached
  float ma5v = 72.0f;                       // ESP32-C3 CPU + Wi-Fi STA baseline
  if (WiFi.getMode() != WIFI_STA || WiFi.softAPgetStationNum() > 0) ma5v += 22.0f;
  if (millis() - lastHttpActivityMs < 600) ma5v += 11.0f;   // active telemetry TX burst
  if (ledActive) ma5v += 18.0f * (LED_BLUE / 255.0f);       // WS2812 blue pixel
  if (imuOk) ma5v += 3.6f;                                  // MPU6050
  ma5v += 0.5f;                                             // AD8232 + TTP223
  float watts = 5.0f * ma5v * 0.001f;
  if (!chg) watts *= 1.13f;                                 // ~88% 3.7V->5V boost efficiency
  batCurrentMa = ma5v;
  batPowerW = watts;
}

void powerInit() {
  pinMode(PIN_CHARGE_DETECT, CHARGE_ACTIVE_HIGH ? INPUT_PULLDOWN : INPUT_PULLUP);
  // RC probe on PIN_BAT_ADC: floating pin stays <150 mV after pulldown; real divider recharges in <1 us.
  pinMode(PIN_BAT_ADC, INPUT_PULLDOWN);
  delay(2);
  uint32_t mv = analogReadMilliVolts(PIN_BAT_ADC);
  float vProbe = (mv / 1000.0f) * ((BAT_R1_KOHM + BAT_R2_KOHM) / BAT_R2_KOHM);
  if (mv >= 250 && vProbe >= 2.50f && vProbe <= 4.55f) {
    batAdcPresent = true;
    batV = (batV_prev >= 2.50f && batV_prev <= 4.55f) ? batV_prev : vProbe;
    batPct = voltageToPct(batV);
    Serial.printf("Battery ADC detected on GPIO%d: %.2f V (%.0f%%)\n", PIN_BAT_ADC, (double)batV, (double)batPct);
  } else {
    batAdcPresent = false;
    Serial.printf("Battery ADC not detected on GPIO%d (probe %lu mV) - using 5V rail status\n",
                  PIN_BAT_ADC, (unsigned long)mv);
  }
  uint16_t cfg = 0;
  if (inaRead16(0x00, cfg) && inaWrite16(0x00, 0x399F) && inaWrite16(0x05, 4096)) {
    inaOk = true;
    inaSample();
    Serial.printf("INA219 detected at 0x%02X: %.2f W (%.0f mA)\n",
                  INA219_ADDR, (double)batPowerW, (double)batCurrentMa);
  }
  updatePowerTelemetry();
}

// ---------------- web page ----------------
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ARC REACTOR MK-I</title><style>
:root{--line:#103a5a;--cy:#4cc9f0;--tx:#d9ecff;--mut:#6f8ea8;--red:#ff5a6e;--grn:#2de08a;--amb:#ffc247}
*{box-sizing:border-box}
body{margin:0;min-height:100vh;color:var(--tx);font-family:system-ui,Segoe UI,Roboto,sans-serif;background:radial-gradient(1200px 600px at 50% -10%,#0b2238 0,#030810 62%) #030810}
.mono,.chip,h2,.lab,summary,.sys,button,.pwr,.pstat,.psrc{font-family:ui-monospace,SFMono-Regular,Consolas,Menlo,monospace}
header{display:flex;flex-wrap:wrap;align-items:center;gap:14px;padding:14px 18px;border-bottom:1px solid var(--line)}
h1{margin:0;font-size:clamp(16px,3.4vw,24px);letter-spacing:.06em}h1 span{color:var(--cy);font-weight:400}
.sys{display:flex;align-items:center;gap:8px;font-size:12px;letter-spacing:.12em;color:var(--grn)}
.dot{width:10px;height:10px;border-radius:50%;background:var(--grn);box-shadow:0 0 10px var(--grn)}
.sys.off{color:var(--red)}.sys.off .dot{background:var(--red);box-shadow:0 0 10px var(--red)}
.hdr-r{margin-left:auto;display:flex;align-items:center;gap:10px;flex-wrap:wrap;justify-content:flex-end}
.chips{display:flex;gap:8px;flex-wrap:wrap}
.chip{border:1px solid var(--line);background:#06131f;border-radius:6px;padding:7px 10px;font-size:12px;color:var(--cy);letter-spacing:.08em}
.chip.warn{color:var(--amb);border-color:#6b5320}
.pwr{position:relative;display:flex;align-items:center;gap:10px;padding:6px 12px 6px 8px;border:1px solid var(--line);border-radius:10px;background:linear-gradient(135deg,#071929,#04101b);cursor:pointer;transition:border-color .3s,box-shadow .3s;user-select:none}
.pwr:hover{border-color:var(--cy)}
.pwr.chg{border-color:rgba(45,224,138,.55);animation:pGlow 2.2s ease-in-out infinite}
.pwr.low{border-color:rgba(255,90,110,.65);animation:pWarn 1.2s ease-in-out infinite}
.pcore{position:relative;width:36px;height:36px;flex:none;display:grid;place-items:center}
.pcore svg{width:36px;height:36px}
.pring{transform-origin:18px 18px;animation:pSpin 8s linear infinite}
.pwr.chg .pring{animation-duration:2.4s}
.pbolt{opacity:.18;transition:opacity .3s;transform-origin:18px 18px}
.pwr.chg .pbolt{opacity:1;animation:pPulse 1.2s ease-in-out infinite}
.pcol{display:flex;flex-direction:column;gap:4px;min-width:96px}
.prow{display:flex;align-items:center;gap:6px;font-size:12px;line-height:1}
.ppct{font-size:15px;font-weight:700;color:var(--cy)}
.pwr.chg .ppct{color:var(--grn)}.pwr.low .ppct{color:var(--red)}
.pvolt{font-size:11px;color:var(--mut)}
.batico{position:relative;width:30px;height:14px;border:1.5px solid var(--cy);border-radius:3px;padding:1.5px;display:flex;align-items:center}
.batico:after{content:"";position:absolute;right:-4.5px;top:3px;width:2.5px;height:5px;border-radius:0 2px 2px 0;background:var(--cy)}
.pwr.chg .batico{border-color:var(--grn)}.pwr.chg .batico:after{background:var(--grn)}
.pwr.low .batico{border-color:var(--red)}.pwr.low .batico:after{background:var(--red)}
.batfill{position:relative;height:100%;width:0%;border-radius:1.5px;background:var(--cy);transition:width .5s ease,background .4s ease;overflow:hidden}
.pwr.chg .batfill{background:linear-gradient(90deg,#1cc978,#2de08a)}
.pwr.chg .batfill:after{content:"";position:absolute;inset:0;background:linear-gradient(90deg,transparent,rgba(255,255,255,.55),transparent);animation:pFlow 1.3s linear infinite}
.pwr.low .batfill{background:var(--red)}
.pstat{display:inline-flex;align-items:center;gap:5px;font-size:10px;letter-spacing:.1em;padding:2px 6px;border-radius:4px;background:#0a2236;color:var(--cy);border:1px solid #134164;width:fit-content}
.pstat i{width:6px;height:6px;border-radius:50%;background:var(--cy);box-shadow:0 0 6px var(--cy)}
.pwr.chg .pstat{background:rgba(45,224,138,.12);color:var(--grn);border-color:rgba(45,224,138,.45)}
.pwr.chg .pstat i{background:var(--grn);box-shadow:0 0 8px var(--grn);animation:pPulse 1s ease-in-out infinite}
.pwr.low .pstat{background:rgba(255,90,110,.12);color:var(--red);border-color:rgba(255,90,110,.45)}
.pwr.low .pstat i{background:var(--red);box-shadow:0 0 8px var(--red);animation:pPulse .9s ease-in-out infinite}
.pwat{display:flex;flex-direction:column;align-items:flex-end;gap:4px;padding-left:10px;border-left:1px solid var(--line);min-width:88px}
.pwval{font-size:14px;font-weight:700;color:var(--tx);display:flex;align-items:baseline;gap:4px}
.psrc{font-size:9px;padding:1px 4px;border-radius:3px;background:#0b263c;color:var(--mut);letter-spacing:.08em}
.pma{font-size:11px;color:var(--mut);display:flex;align-items:center;gap:6px}
.pwave{display:inline-flex;align-items:flex-end;gap:2px;height:12px}
.pwave i{width:2.5px;border-radius:1px;background:var(--cy);height:4px;transition:height .2s ease,opacity .2s ease}
.pwr.chg .pwave i{background:var(--grn)}
.ppop{display:none;position:absolute;right:0;top:calc(100% + 8px);width:min(310px,90vw);background:rgba(6,17,29,.97);border:1px solid var(--cy);border-radius:10px;padding:12px;z-index:30;box-shadow:0 12px 32px rgba(0,0,0,.6);cursor:default}
.ppop.open{display:block}
.ppop h3{margin:0 0 8px;font-size:11px;letter-spacing:.14em;color:var(--cy);display:flex;justify-content:space-between}
.pspark{width:100%;height:34px;margin-top:8px;display:block;background:#040d17;border-radius:5px;border:1px solid #0d2a42}
@keyframes pSpin{to{transform:rotate(360deg)}}
@keyframes pFlow{0%{transform:translateX(-100%)}100%{transform:translateX(200%)}}
@keyframes pPulse{0%,100%{opacity:.55;transform:scale(.92)}50%{opacity:1;transform:scale(1.08)}}
@keyframes pGlow{0%,100%{box-shadow:0 0 6px rgba(45,224,138,.2)}50%{box-shadow:0 0 16px rgba(45,224,138,.5)}}
@keyframes pWarn{0%,100%{box-shadow:0 0 6px rgba(255,90,110,.2)}50%{box-shadow:0 0 16px rgba(255,90,110,.55)}}
main{padding:14px 18px 28px;display:grid;gap:14px}
.panel{background:rgba(7,18,31,.88);border:1px solid var(--line);border-radius:10px;padding:12px 14px}
h2{margin:0 0 10px;font-size:12px;letter-spacing:.16em;color:var(--cy)}
.top{display:flex;justify-content:space-between;align-items:flex-start;gap:12px;flex-wrap:wrap}
.hr{display:flex;align-items:baseline;gap:8px}.lab{font-size:11px;letter-spacing:.14em;color:var(--mut)}
#bpm{font-size:clamp(40px,8vw,64px);font-weight:700;color:var(--red);line-height:1}
canvas{width:100%;height:clamp(260px,46vh,520px);display:block;border-radius:8px;background:#040d17}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(250px,1fr));gap:14px}
.big{font-size:clamp(26px,5vw,38px);font-weight:700;line-height:1.1;color:var(--cy)}
.sub{color:var(--mut);font-size:13px;min-height:18px;margin-top:4px}
.row2{display:flex;align-items:center;justify-content:space-between;gap:10px}
.pr{display:flex;gap:26px;margin-bottom:10px}.pr b{display:block;font-size:26px}
.ax{display:flex;align-items:center;gap:8px;margin:7px 0;font-size:12px}
.ax span{width:12px;color:var(--mut)}.ax b{width:44px;text-align:right;font-weight:600}
.trk{position:relative;flex:1;height:8px;background:#0a1a2a;border-radius:4px}
.trk:after{content:"";position:absolute;left:50%;top:-2px;bottom:-2px;width:1px;background:#244a68}
.trk i{position:absolute;top:0;bottom:0;background:var(--cy);border-radius:4px}
.kv{display:flex;justify-content:space-between;align-items:center;padding:6px 0;border-bottom:1px solid #0d2a42;font-size:13px}
.kv span{color:var(--mut)}.kv:last-child{border:0}
.bars{display:inline-flex;gap:3px;align-items:flex-end;height:16px;margin-left:8px}
.bars i{width:4px;background:var(--grn);opacity:.2}.bars i:nth-child(1){height:4px}.bars i:nth-child(2){height:7px}.bars i:nth-child(3){height:10px}.bars i:nth-child(4){height:13px}.bars i:nth-child(5){height:16px}
button{background:#0a2236;color:var(--cy);border:1px solid var(--line);border-radius:6px;padding:8px 12px;margin:6px 6px 0 0;font-size:12px;letter-spacing:.08em}
details summary{cursor:pointer;color:var(--cy);font-size:12px;letter-spacing:.16em}
#hint{margin-top:10px;color:var(--amb);font-size:13px}
</style></head><body>
<header><h1>ARC REACTOR MK-I <span>// TELEMETRY SYSTEM</span></h1>
<div class="sys off" id="sys"><i class="dot"></i><span id="systxt">CONNECTING</span></div>
<div class="hdr-r">
<div class="chips"><div class="chip" id="cLink">LINK --</div><div class="chip" id="cLeads">LEADS --</div><div class="chip" id="cImu">IMU --</div></div>
<div class="pwr" id="pwrHud" title="Click for power & battery details">
  <div class="pcore">
    <svg viewBox="0 0 36 36">
      <circle cx="18" cy="18" r="15" fill="none" stroke="#103a5a" stroke-width="2"/>
      <circle class="pring" id="pRing" cx="18" cy="18" r="15" fill="none" stroke="#4cc9f0" stroke-width="2" stroke-dasharray="7 5"/>
      <circle id="pArc" cx="18" cy="18" r="11" fill="none" stroke="#4cc9f0" stroke-width="2.4" stroke-linecap="round" stroke-dasharray="69" stroke-dashoffset="0" transform="rotate(-90 18 18)"/>
      <path class="pbolt" id="pBolt" d="M19 10l-5 9h4l-1 7 5-9h-4z" fill="#2de08a"/>
    </svg>
  </div>
  <div class="pcol">
    <div class="prow"><span class="ppct" id="pPct">--%</span><div class="batico"><div class="batfill" id="pFill"></div></div><span class="pvolt" id="pVolt">5V</span></div>
    <div class="pstat" id="pState"><i></i><span id="pStateTxt">ON BATTERY</span></div>
  </div>
  <div class="pwat">
    <div class="pwval"><span id="pWatt">-.-- W</span><span class="psrc" id="pSrc">EST</span></div>
    <div class="pma"><span id="pMa">-- mA</span><span class="pwave" id="pWave"><i></i><i></i><i></i><i></i><i></i><i></i></span></div>
  </div>
  <div class="ppop" id="pPop">
    <h3><span>REACTOR POWER CORE</span><span id="pPopMode">5V BOOST</span></h3>
    <div class="kv"><span>SUPPLY STATE</span><b id="pPopState">--</b></div>
    <div class="kv"><span>BATTERY CELL</span><b id="pPopBat">--</b></div>
    <div class="kv"><span>POWER DRAW</span><b id="pPopPwr">--</b></div>
    <div class="kv"><span>TELEMETRY SOURCE</span><b id="pPopSrc">--</b></div>
    <svg class="pspark" id="pSpark" viewBox="0 0 120 30" preserveAspectRatio="none"><polyline id="pSparkLine" fill="none" stroke="#4cc9f0" stroke-width="1.6" points="0,15 120,15"/></svg>
  </div>
</div>
</div></header>
<main>
<section class="panel"><div class="top"><h2>ECG LIVE</h2>
<div class="hr"><span class="lab">HEART RATE</span><span id="bpm">--</span><span class="lab">BPM</span></div></div>
<canvas id="c"></canvas></section>
<div class="grid">
<section class="panel"><h2>STEPS</h2><div class="big" id="steps">--</div><div class="sub" id="walk"></div>
<button onclick="cmd('resetsteps')">RESET STEPS</button></section>
<section class="panel"><h2>POSTURE</h2><div class="row2"><div><div class="big" id="pose">--</div><div class="sub" id="psub"></div></div>
<svg viewBox="0 0 100 100" width="84" height="84"><g id="fig" style="transform-origin:50px 50px;transition:transform .4s" fill="#7fa6c4">
<circle cx="50" cy="20" r="9"/><rect x="41" y="31" width="18" height="38" rx="8"/><rect x="42" y="68" width="7" height="24" rx="3"/><rect x="51" y="68" width="7" height="24" rx="3"/>
<circle id="chest" cx="50" cy="44" r="4" fill="#ff5a6e"/></g></svg></div></section>
<section class="panel"><h2>IMU ORIENTATION</h2>
<div class="pr"><div><span class="lab">PITCH</span><b id="pitch">--</b></div><div><span class="lab">ROLL</span><b id="roll">--</b></div></div>
<div class="ax mono"><span>X</span><div class="trk"><i id="bx"></i></div><b id="vx">0.00</b></div>
<div class="ax mono"><span>Y</span><div class="trk"><i id="by"></i></div><b id="vy">0.00</b></div>
<div class="ax mono"><span>Z</span><div class="trk"><i id="bz"></i></div><b id="vz">0.00</b></div>
<div class="sub" id="calst"></div></section>
<section class="panel"><h2>DATA STREAM</h2>
<div class="kv"><span>PACKETS RECEIVED</span><b id="pk">0</b></div>
<div class="kv"><span>ERRORS</span><b id="er">0</b></div>
<div class="kv"><span>SIGNAL</span><b><span id="sig">--</span><span class="bars" id="bars"><i></i><i></i><i></i><i></i><i></i></span></b></div>
<div class="kv"><span>ECG SAMPLE RATE</span><b id="fsr">--</b></div>
<div class="kv"><span>DISPLAY DELAY</span><b id="delay">--</b></div></section>
</div>
<details class="panel"><summary>ORIENTATION SETUP (ONE TIME)</summary>
<button onclick="cal('up','Stand straight and still')">1. STAND STRAIGHT</button>
<button onclick="cal('front','Lie flat on your back')">2. LIE ON BACK</button>
<button onclick="cmd('resetcal')">RESET</button>
<div id="hint">Press a button, then take that pose within 5 seconds and hold still. Double tap the touch pad to sleep the system.</div></details>
</main>
<script>
const $=id=>document.getElementById(id),cv=$('c'),g=cv.getContext('2d');
const N=1250,TARGET=125;
let FSR=250,q=[],disp=[],seq=0,playing=false,acc=0,lastT=0,lo=-100,hi=100,ok=0,err=0,lastOk=0,dpr=1;
function fit(){dpr=devicePixelRatio||1;cv.width=Math.round(cv.clientWidth*dpr);cv.height=Math.round(cv.clientHeight*dpr)}
addEventListener('resize',fit);fit();
function draw(){
  const w=cv.width,h=cv.height;g.clearRect(0,0,w,h);
  g.lineWidth=1;g.strokeStyle='#0d2a42';g.beginPath();
  const sx=w*50/N;for(let x=0;x<w;x+=sx){g.moveTo(x,0);g.lineTo(x,h)}
  for(let i=1;i<8;i++){g.moveTo(0,i*h/8);g.lineTo(w,i*h/8)}
  g.stroke();
  if(disp.length<2)return;
  let mn=1e9,mx=-1e9;for(const v of disp){if(v<mn)mn=v;if(v>mx)mx=v}
  lo+=(mn-lo)*.05;hi+=(mx-hi)*.05;
  const span=Math.max(hi-lo,200),mid=(hi+lo)/2,k=h*.82/span,x0=w-disp.length*w/N,p=new Path2D();
  for(let i=0;i<disp.length;i++){const x=x0+i*w/N,y=h/2-(disp[i]-mid)*k;i?p.lineTo(x,y):p.moveTo(x,y)}
  g.lineJoin='round';g.strokeStyle='rgba(255,90,110,.22)';g.lineWidth=7*dpr;g.stroke(p);
  g.strokeStyle='#ff5a6e';g.lineWidth=2*dpr;g.stroke(p);
}
// Smooth playback: samples arrive in bursts, but are shown at a steady 250/s from a small buffer.
function frame(t){
  requestAnimationFrame(frame);
  const dt=Math.min(100,t-(lastT||t));lastT=t;
  if(!playing&&q.length>=TARGET)playing=true;
  if(playing){
    if(q.length>TARGET*6)q.splice(0,q.length-TARGET);
    const e=(q.length-TARGET)/TARGET;
    acc+=dt*FSR/1000*(1+Math.max(-.2,Math.min(.5,e*.25)));
    const n=Math.floor(acc);acc-=n;
    if(n>0&&q.length){disp.push(...q.splice(0,n));if(disp.length>N)disp.splice(0,disp.length-N)}
  }
  draw();
}
requestAnimationFrame(frame);
const POSE=['DETECTING','UPRIGHT','LYING ON BACK','LYING ON STOMACH','UPSIDE DOWN','LYING ON SIDE','TILTED'];
const ANG=[0,0,90,90,180,90,0];
const pHist=[];let pPhase=0;
$('pwrHud').addEventListener('click',e=>{e.stopPropagation();$('pPop').classList.toggle('open')});
$('pPop').addEventListener('click',e=>e.stopPropagation());
document.addEventListener('click',()=>$('pPop').classList.remove('open'));
function updatePower(j){
  const chg=!!j.chg,hasBat=!!j.bs&&j.bp>=0,pct=hasBat?Math.max(0,Math.min(100,Math.round(j.bp))):-1;
  const low=!chg&&hasBat&&pct<20,hud=$('pwrHud');
  hud.className='pwr'+(chg?' chg':(low?' low':''));
  const col=chg?'#2de08a':(low?'#ff5a6e':'#4cc9f0');
  $('pRing').setAttribute('stroke',col);
  $('pArc').setAttribute('stroke',col);
  $('pArc').setAttribute('stroke-dashoffset',hasBat?(69*(1-pct/100)).toFixed(1):'0');
  $('pPct').textContent=hasBat?(pct+'%'):'5V';
  $('pFill').style.width=(hasBat?pct:100)+'%';
  $('pVolt').textContent=hasBat?(j.bv.toFixed(2)+'V'):'RAIL';
  $('pStateTxt').textContent=chg?'CHARGING':'ON BATTERY';
  const pw=typeof j.pw==='number'?j.pw:0,ma=typeof j.ma==='number'?Math.round(j.ma):0;
  $('pWatt').textContent=pw.toFixed(2)+' W';
  $('pMa').textContent=ma+' mA';
  $('pSrc').textContent=j.pm?'INA':'EST';
  pPhase=(pPhase+1)%12;
  const amp=Math.min(1,Math.max(.25,pw/1.2));
  [...$('pWave').children].forEach((b,i)=>{
    const w=.45+.55*Math.sin((pPhase*.6)+(chg?-i*.9:i*.7));
    b.style.height=Math.max(3,Math.round(12*amp*w))+'px';
    b.style.opacity=(.45+.55*w).toFixed(2);
  });
  pHist.push(pw);if(pHist.length>40)pHist.shift();
  if(pHist.length>1){
    const mn=Math.min(...pHist)*.9,mx=Math.max(...pHist,mn+.1)*1.05;
    const pts=pHist.map((v,i)=>(i*120/(pHist.length-1)).toFixed(1)+','+(28-((v-mn)/(mx-mn))*24).toFixed(1)).join(' ');
    $('pSparkLine').setAttribute('points',pts);
    $('pSparkLine').setAttribute('stroke',col);
  }
  $('pPopMode').textContent=chg?'USB 5V IN':'3.7V BOOST';
  $('pPopState').textContent=chg?'CHARGING':'ON BATTERY';
  $('pPopBat').textContent=hasBat?(pct+'% ('+j.bv.toFixed(2)+' V)'):'No ADC (wire GPIO0)';
  $('pPopPwr').textContent=pw.toFixed(2)+' W ('+ma+' mA)';
  $('pPopSrc').textContent=j.pm?'INA219 I2C (0x40)':'Live Subsystem Est.';
}
function axis(id,v){const a=Math.min(1,Math.abs(v)),i=$('b'+id);i.style.left=(v>=0?50:50-a*50)+'%';i.style.width=(a*50)+'%';$('v'+id).textContent=v.toFixed(2)}
function ui(j){
  if(j.fs>100&&j.fs<400)FSR=j.fs;
  updatePower(j);
  $('bpm').textContent=j.bpm>0?j.bpm:'--';
  $('cLeads').textContent=j.off?'LEADS OFF':'LEADS OK';$('cLeads').className='chip'+(j.off?' warn':'');
  $('cLink').textContent=j.rssi?'WI-FI '+j.rssi+' dBm':'HOTSPOT';
  $('sig').textContent=j.rssi?j.rssi+' dBm':'HOTSPOT';
  const nb=!j.rssi?5:j.rssi>-55?5:j.rssi>-65?4:j.rssi>-72?3:j.rssi>-80?2:1;
  [...$('bars').children].forEach((b,i)=>b.style.opacity=i<nb?1:.2);
  $('cImu').textContent=j.imu?'IMU OK':'IMU OFFLINE';$('cImu').className='chip'+(j.imu?'':' warn');
  if(!j.imu){$('steps').textContent='--';$('pose').textContent='IMU OFFLINE';$('psub').textContent='check MPU6050 wiring';return}
  $('steps').textContent=j.steps.toLocaleString();
  const p=j.pose;let label=POSE[p],sub=p==1?'standing or sitting':'';
  if(p==1&&j.walk){label='WALKING';sub='upright, steps detected'}
  $('walk').textContent=j.walk?'WALKING':'';
  $('pose').textContent=label;$('psub').textContent=sub;
  $('fig').style.transform='rotate('+ANG[p]+'deg)';
  $('chest').style.opacity=p==3?0:(p==5?.5:1);
  $('pitch').textContent=j.pr[0]+'\u00b0';$('roll').textContent=j.pr[1]+'\u00b0';
  axis('x',j.g[0]);axis('y',j.g[1]);axis('z',j.g[2]);
  $('calst').textContent=(j.cal&3)==3?'axes calibrated':'default axes - calibrate below';
}
async function poll(){
  const ctl=new AbortController(),to=setTimeout(()=>ctl.abort(),1500);
  try{
    const r=await fetch('/data?seq='+seq,{cache:'no-store',signal:ctl.signal}),j=await r.json();
    clearTimeout(to);seq=j.seq;q.push(...j.y);ok++;lastOk=performance.now();ui(j);
  }catch(e){clearTimeout(to);err++}
  setTimeout(poll,110);
}
poll();
setInterval(()=>{
  const on=performance.now()-lastOk<2000;
  $('sys').className='sys'+(on?'':' off');
  $('systxt').textContent=on?'SYSTEM ONLINE':(ok?'SYSTEM OFFLINE':'CONNECTING');
  $('pk').textContent=ok;$('er').textContent=err;$('delay').textContent=Math.round(q.length*1000/FSR)+' ms';$('fsr').textContent=Math.round(FSR)+' Hz';
},300);
function cmd(c){return fetch('/cmd?c='+c)}
function cal(c,msg){let n=5;const iv=setInterval(()=>{
  if(n>0){$('hint').textContent=msg+' - capturing in '+n+'s';n--}
  else{clearInterval(iv);cmd(c).then(()=>$('hint').textContent='Saved.').catch(()=>$('hint').textContent='Failed, try again')}
},1000)}
</script></body></html>)HTML";

// ---------------- web server (ESP-IDF httpd: own task, keep-alive, never blocks on idle sockets) ----------------
static bool qval(httpd_req_t* req, const char* key, char* out, size_t n) {
  char q[64];
  if (httpd_req_get_url_query_str(req, q, sizeof q) != ESP_OK) return false;
  return httpd_query_key_value(q, key, out, n) == ESP_OK;
}

static esp_err_t hRoot(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

// Browser asks for everything after the last ECG sample number it already has.
static esp_err_t hData(httpd_req_t* req) {
  lastHttpActivityMs = millis();
  char v[16] = {0};
  uint32_t h = head;
  uint32_t from = qval(req, "seq", v, sizeof v) ? (uint32_t)strtoul(v, nullptr, 10) : 0;
  if (from > h || h - from > BUF - 16) from = h > 250 ? h - 250 : 0;   // resync
  uint32_t cnt = h - from;
  if (cnt > 125) cnt = 125;

  String j;
  j.reserve(1650);
  j += "{\"seq\":";   j += (unsigned long)(from + cnt);
  j += ",\"bpm\":";   j += (int)bpm;
  j += ",\"fs\":";    j += (int)lroundf((float)fsMeas);
  j += ",\"off\":";   j += leadsOff ? 1 : 0;
  j += ",\"imu\":";   j += imuOk ? 1 : 0;
  j += ",\"steps\":"; j += (unsigned long)steps;
  j += ",\"pose\":";  j += (int)pose;
  j += ",\"walk\":";  j += walking ? 1 : 0;
  j += ",\"cal\":";   j += (unsigned long)cal.flags;
  j += ",\"rssi\":";  j += (WiFi.status() == WL_CONNECTED) ? (int)WiFi.RSSI() : 0;
  j += ",\"bv\":";    j += String((float)batV, 2);
  j += ",\"bp\":";    j += (int)lroundf((float)batPct);
  j += ",\"chg\":";   j += charging ? 1 : 0;
  j += ",\"pw\":";    j += String((float)batPowerW, 2);
  j += ",\"ma\":";    j += (int)lroundf((float)batCurrentMa);
  j += ",\"pm\":";    j += inaOk ? 1 : 0;
  j += ",\"bs\":";    j += (batAdcPresent || (inaOk && batPct >= 0.0f)) ? 1 : 0;
  j += ",\"pr\":[";   j += (int)pitchDeg; j += ','; j += (int)rollDeg;
  j += "],\"g\":[";   j += String((float)gx, 2); j += ',';
  j += String((float)gy, 2); j += ','; j += String((float)gz, 2);
  j += "],\"y\":[";
  for (uint32_t i = 0; i < cnt; i++) {
    if (i) j += ',';
    j += (int)buf[(from + i) % BUF];
  }
  j += "]}";
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, j.c_str(), j.length());
}

// Buttons on the page: set orientation reference poses, reset steps.
static esp_err_t hCmd(httpd_req_t* req) {
  char c[16] = {0};
  if (!qval(req, "c", c, sizeof c)) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing c");
    return ESP_FAIL;
  }
  V3 g = { gx, gy, gz };
  bool calChanged = true;
  if      (!strcmp(c, "up"))         { cal.U = g; cal.flags |= 1; }
  else if (!strcmp(c, "front"))      { cal.F = g; cal.flags |= 2; }
  else if (!strcmp(c, "resetcal"))   { cal = Cal{ {0, 1, 0}, {0, 0, 1}, 0 }; }
  else if (!strcmp(c, "resetsteps")) { steps = 0; stepsRtc = 0; calChanged = false; }
  else { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad command"); return ESP_FAIL; }
  if (calChanged) { rebuildBasis(); saveCal(); }
  return httpd_resp_send(req, "ok", HTTPD_RESP_USE_STRLEN);
}

void startWeb() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.stack_size = 8192;
  c.task_priority = 2;               // below the ECG sampler (3)
  c.max_open_sockets = 5;
  c.lru_purge_enable = true;         // drop stale browser sockets instead of refusing new ones
  c.recv_wait_timeout = 3;
  c.send_wait_timeout = 3;
  if (httpd_start(&web, &c) != ESP_OK) { Serial.println("Web server failed to start"); return; }
  const httpd_uri_t routes[] = {
    { "/",     HTTP_GET, hRoot, nullptr },
    { "/data", HTTP_GET, hData, nullptr },
    { "/cmd",  HTTP_GET, hCmd,  nullptr },
  };
  for (const auto& r : routes) httpd_register_uri_handler(web, &r);
}

// ---------------- Wi-Fi ----------------
void startWifi() {
  WiFi.persistent(false);
  if (WIFI_SSID[0]) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);   // many Super Mini clones cannot join without this
    WiFi.setSleep(false);                 // no modem power-save: removes 100+ ms lag spikes
    Serial.printf("Joining '%s' ", WIFI_SSID);
    for (int i = 0; i < 80 && WiFi.status() != WL_CONNECTED; i++) { delay(250); Serial.print('.'); }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("Open http://%s\n", WiFi.localIP().toString().c_str());
      return;
    }
    // status 1 = network not found (5 GHz / too far), 4 or 6 = usually wrong password
    Serial.printf("Wi-Fi join failed, status=%d. Networks the C3 can see:\n", (int)WiFi.status());
    int n = WiFi.scanNetworks();
    for (int i = 0; i < n; i++)
      Serial.printf("  %s  (%d dBm, ch %d)\n", WiFi.SSID(i).c_str(), (int)WiFi.RSSI(i), (int)WiFi.channel(i));
    Serial.println("Starting hotspot instead");
  }
  WiFi.mode(WIFI_SSID[0] ? WIFI_AP_STA : WIFI_AP);   // hotspot stays up while loop() keeps retrying home Wi-Fi
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.setSleep(false);
  Serial.printf("Join '%s' (pass %s), open http://%s\n", AP_SSID, AP_PASS,
                WiFi.softAPIP().toString().c_str());
}

// ---------------- touch pad, blue LED, deep sleep ----------------
bool touchNow() { return digitalRead(PIN_TOUCH) == HIGH; }

void goToSleep() {
  LED_SET(0, 0, 0);                              // a pixel keeps its last colour, so send "off"
  ledActive = false;
  delay(5);
  sleeping = true;
  stepsRtc = steps;                              // keep the step count through sleep
  if (batAdcPresent && batV > 2.5f) batV_prev = batV;
  if (web) httpd_stop(web);
  WiFi.mode(WIFI_OFF);
  if (imuStarted) { delay(100); mpuWrite(0x6B, 0x40); }   // MPU6050 into its own sleep mode
  uint32_t t0 = millis();
  while (touchNow() && millis() - t0 < 3000) delay(10);   // finger must be off the pad first
  delay(50);
  Serial.println("Deep sleep. Double tap the touch pad to wake.");
  Serial.flush();
#if defined(ESP_IDF_VERSION_VAL) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
  esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(1ULL << PIN_TOUCH, ESP_GPIO_WAKEUP_GPIO_HIGH);
#else
  esp_deep_sleep_enable_gpio_wakeup(1ULL << PIN_TOUCH, ESP_GPIO_WAKEUP_GPIO_HIGH);
#endif
  esp_deep_sleep_start();
}

// Woken by tap #1. Needs tap #2 in time, otherwise it was an accidental touch.
void waitForSecondTap() {
  uint32_t t0 = millis();
  bool wasDown = touchNow();                     // finger may still be on the pad
  while (millis() - t0 < WAKE_WINDOW_MS) {
    bool down = touchNow();
    if (down && !wasDown) return;                // second tap: stay awake
    wasDown = down;
    delay(5);
  }
  goToSleep();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TOUCH, INPUT_PULLDOWN);            // no phantom taps if the pad is not wired yet
  LED_SET(0, 0, 0);                              // pixel off

  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) waitForSecondTap();
  else if (!START_ON_POWER_UP) goToSleep();
  LED_SET(0, 0, LED_BLUE);                       // system is active: blue
  ledActive = true;
  steps = stepsRtc;

  pinMode(PIN_LOP, INPUT);
  pinMode(PIN_LON, INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  notch.init(MAINS_HZ, 10.0f);
  loadCal();
  imuStarted = imuInit();
  powerInit();
  startWifi();
  startWeb();
  xTaskCreate(sampler, "ecg", 4096, nullptr, 3, nullptr);        // ECG: highest priority
  if (imuStarted) xTaskCreate(imuTask, "imu", 4096, nullptr, 2, nullptr);
  else Serial.println("MPU6050 not found - check SDA/SCL (GPIO4/GPIO5) wiring. ECG still works.");
  activatedAt = millis();
}

// Double tap on the touch pad while running = sleep.
void loop() {
  static bool wasDown = touchNow();
  static uint32_t lastTap = 0;
  bool down = touchNow();
  uint32_t now = millis();
  if (down && !wasDown && now - activatedAt > 1500) {
    uint32_t gap = now - lastTap;
    if (lastTap && gap <= DOUBLE_TAP_MS) { if (gap > 80) goToSleep(); }
    else lastTap = now;
  }
  wasDown = down;

  // Keep trying the home Wi-Fi in the background (the router may boot slower than the board).
  // Only while nobody is on our hotspot, so the dashboard does not stutter.
  static uint32_t lastTry = 0;
  if (WIFI_SSID[0] && WiFi.status() != WL_CONNECTED && now - lastTry > 20000 &&
      WiFi.softAPgetStationNum() == 0) {
    lastTry = now;
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
  static bool wasUp = (WiFi.status() == WL_CONNECTED);
  bool up = (WiFi.status() == WL_CONNECTED);
  if (up && !wasUp) Serial.printf("Home Wi-Fi joined: http://%s\n", WiFi.localIP().toString().c_str());
  wasUp = up;

  static uint32_t lastPwrMs = 0;
  if (now - lastPwrMs >= 500) {
    lastPwrMs = now;
    if (!imuStarted && inaOk) inaSample();
    updatePowerTelemetry();
  }

  delay(5);
}
