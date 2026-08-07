/*
 * ============================================================
 *  SMART IRRIGATION SYSTEM  (Arduino AVR: Uno / Nano / Pro Mini)
 * ============================================================
 *  Sensors : Capacitive soil moisture (A0), HC-SR04 ultrasonic tank level
 *  Actuator: 5V relay -> water pump
 *  Display : SH1106 1.3" 128x64 OLED (I2C 0x3C)
 *
 *  Design notes:
 *   - Fully NON-BLOCKING (millis() state machine). The pump can be
 *     stopped mid-burst the instant the tank runs low.
 *   - FAIL-SAFE: an invalid/failed ultrasonic read is treated as
 *     "tank empty", so a disconnected sensor can never run the pump dry.
 *   - No String objects (avoids heap fragmentation on AVR).
 *   - Median-filtered distance + averaged soil reads to reject noise.
 *   - Hardware watchdog auto-recovers from any lock-up.
 * ============================================================
 */

#include <Wire.h>
#include <U8g2lib.h>
#if defined(__AVR__)
  #include <avr/wdt.h>          // Hardware watchdog (AVR only)
#endif

// ---------------- OLED (1.3" I2C, SH1106) ----------------
// U8g2 carries per-panel vertical/column offset profiles that the Adafruit
// driver lacks -- the reason the top of the screen was blank before.
// If the TOP is STILL blank/clipped after uploading, comment the NONAME line
// and uncomment ONE alternate below, then re-upload (nothing else changes).
U8G2_SH1106_128X64_NONAME_F_HW_I2C  display(U8G2_R0, U8X8_PIN_NONE);
// NOTE: On this particular panel the visible glass only shows a LOWER BAND
// of the 128x64 framebuffer -- the top ~half is clipped by a fixed hardware
// offset that no SH1106 profile (NONAME/WINSTAR/VCOMH0) shifts. The whole
// report is therefore packed into the visible band (see VIS_TOP in updateOLED).
// If you later get a panel that shows the full screen, raise the text
// baselines (e.g. 9/25/41/57) to use all 64 rows.

// ---------------- Pins ----------------
const uint8_t RELAY_PIN = 2;
const uint8_t TRIG_PIN  = 3;
const uint8_t ECHO_PIN  = 4;
const uint8_t SOIL_PIN  = A0;

// ---------------- Relay polarity ----------------
// Most cheap 5V relay boards are ACTIVE-LOW (LOW energises coil = pump ON).
// If yours is active-high, just swap these two lines. Nothing else changes.
const uint8_t RELAY_ON  = LOW;
const uint8_t RELAY_OFF = HIGH;

// ---------------- Calibration ----------------
// Capacitive sensor: HIGHER raw value = DRIER soil. Tune on your own plant.
const int SOIL_DRY_THRESHOLD = 600;   // >= this  -> DRY  (start watering)
const int SOIL_WET_THRESHOLD = 450;   // <= this  -> WET  (hysteresis band)
const int EMPTY_TANK_CM      = 30;    // >= this distance -> reservoir empty (0%)
const int TANK_FULL_CM       = 5;     // <= this distance -> reservoir full  (100%)

// Percentage mapping endpoints. Calibrate for YOUR sensor:
//   SOIL_RAW_DRY = raw reading with the probe in dry air / bone-dry soil (-> 0%)
//   SOIL_RAW_WET = raw reading with the probe in a glass of water     (-> 100%)
// Read the raw value on the Serial Monitor in each condition and set these.
const int SOIL_RAW_DRY = 620;         // raw at  0% moisture (driest)
const int SOIL_RAW_WET = 300;         // raw at 100% moisture (wettest)

// Soil-sensor FAULT detection (fail-safe: a bad sensor must never water).
// A connected, powered capacitive sensor reads inside [FAULT_LOW..FAULT_HIGH]
// and is stable between samples. A disconnected/partially-connected AOUT
// floats to an extreme and/or jitters wildly -> treated as FAULT, pump locked.
const int SOIL_FAULT_LOW  = 150;      // below this -> AOUT shorted/floating low
const int SOIL_FAULT_HIGH = 800;      // above this -> AOUT open/floating high
const int SOIL_NOISE_MAX  = 120;      // max sample spread; above -> unstable/loose
const int SOIL_DISCONNECT = 900;      // pull-up probe: >= this raw -> AOUT floating (unplugged)

// ---------------- Timing (non-blocking) ----------------
const unsigned long READ_INTERVAL_MS = 2000;    // sample + refresh cadence
const unsigned long PUMP_RUN_MS      = 5000;    // one watering burst
const unsigned long COOLDOWN_MS      = 10000;   // rest after a burst
const unsigned long WATER_POLL_MS    = 500;     // tank re-check rate while pumping
const unsigned long DISPLAY_REINIT_MS = 180000UL; // 3 min: re-init OLED to clear a latched streak

// ---------------- Ultrasonic ----------------
const unsigned long ECHO_TIMEOUT_US = 30000UL;  // ~5 m ceiling; 0 = timeout
const int     DIST_MIN_CM  = 2;                 // HC-SR04 min reliable range
const int     DIST_MAX_CM  = 400;               // HC-SR04 max reliable range
const uint8_t DIST_SAMPLES = 5;
const uint8_t SOIL_SAMPLES = 5;
// Ultrasonic FAULT detection (fail-safe: a bad sensor must never run the pump
// dry). A disconnected/failed HC-SR04 returns too few valid echoes and/or
// wildly inconsistent ones -> treated as FAULT (tank assumed empty, pump locked).
const uint8_t DIST_MIN_VALID  = 3;    // need >= this many valid pings of DIST_SAMPLES
const int     DIST_SPREAD_MAX = 25;   // cm; valid pings must agree within this

// ---------------- State machine ----------------
enum SystemState { MONITORING, WATERING, COOLDOWN, TANK_EMPTY };
SystemState state = MONITORING;

unsigned long lastReadMs    = 0;
unsigned long stateStartMs  = 0;
unsigned long lastDispInitMs = 0;   // last OLED re-init (streak-clear backstop)

// Cached readings (shared by logic, logging and display)
int         g_soil       = 0;
int         g_soilPct     = 0;      // soil moisture as 0..100 %
bool        g_soilFault   = false;  // true => soil reading not trustworthy
int         g_dist       = -1;      // median distance cm, -1 => invalid/failed read
int         g_tankPct    = -1;      // tank level 0..100 %, -1 => unknown
bool        g_tankFault  = false;   // true => ultrasonic reading not trustworthy
const char* g_soilStatus = "?";
const char* g_pumpStatus = "OFF";

// ============================================================
void setup() {
  Serial.begin(9600);

  pinMode(RELAY_PIN, OUTPUT);
  pinMode(TRIG_PIN,  OUTPUT);
  pinMode(ECHO_PIN,  INPUT);

  setPump(false);                    // FAIL-SAFE: pump off before anything else

  display.begin();
  display.setFont(u8g2_font_5x8_tf);

  display.clearBuffer();
  display.setCursor(0, 54);            // boot text in the bottom band, like the readings
  display.print(F("SYSTEM BOOTING..."));
  display.setCursor(0, 62);
  display.print(F("Smart Irrigation"));
  display.sendBuffer();
  delay(1500);

  Serial.println(F("=================================================="));
  Serial.println(F("SYSTEM BOOT: Smart Irrigation Online"));
  Serial.println(F("=================================================="));

  enterState(MONITORING);

#if defined(__AVR__)
  wdt_enable(WDTO_8S);               // auto-reset if the loop ever hangs > 8s
#endif
}

// ============================================================
void loop() {
#if defined(__AVR__)
  wdt_reset();
#endif

  unsigned long now = millis();

  // Backstop for the display streak: periodically re-run the OLED init to clear
  // any latched/corrupted row, then redraw immediately to minimise the blank.
  // (This only masks it -- the real cure is power-supply decoupling on the OLED.)
  if (now - lastDispInitMs >= DISPLAY_REINIT_MS) {
    lastDispInitMs = now;
    display.begin();
    updateOLED();
  }

  switch (state) {

    // ---- Idle: watch sensors, decide whether to water ----
    case MONITORING:
      if (now - lastReadMs >= READ_INTERVAL_MS) {
        lastReadMs = now;
        sampleSensors();
        logStatus();
        updateOLED();

        if (!tankHasWater()) {
          Serial.println(F("[ALERT] Reservoir empty/sensor fault -> locking pump."));
          enterState(TANK_EMPTY);
        } else if (g_soilFault) {
          // FAIL-SAFE: never water on an untrustworthy soil reading.
          Serial.println(F("[SAFETY] Soil sensor fault -> watering blocked."));
        } else if (g_soil >= SOIL_DRY_THRESHOLD) {
          startWatering();
        }
      }
      break;

    // ---- Pumping: keep watching the tank, stop on time or if it runs low ----
    case WATERING:
      if (now - lastReadMs >= WATER_POLL_MS) {
        lastReadMs = now;
        sampleSensors();
        updateOLED();
        if (!tankHasWater()) {
          Serial.println(F("[SAFETY] Tank ran low mid-burst -> stopping pump."));
          setPump(false);
          enterState(TANK_EMPTY);
          break;
        }
        if (g_soilFault) {
          Serial.println(F("[SAFETY] Soil sensor fault mid-burst -> stopping pump."));
          setPump(false);
          enterState(COOLDOWN);
          break;
        }
      }
      if (now - stateStartMs >= PUMP_RUN_MS) {
        setPump(false);
        Serial.println(F("[PUMP] Watering burst complete."));
        enterState(COOLDOWN);
      }
      break;

    // ---- Rest so we don't over-water before the soil settles ----
    case COOLDOWN:
      if (now - lastReadMs >= READ_INTERVAL_MS) {
        lastReadMs = now;
        sampleSensors();
        updateOLED();
      }
      if (now - stateStartMs >= COOLDOWN_MS) {
        enterState(MONITORING);
      }
      break;

    // ---- Locked out until the reservoir is refilled ----
    case TANK_EMPTY:
      if (now - lastReadMs >= READ_INTERVAL_MS) {
        lastReadMs = now;
        sampleSensors();
        logStatus();
        updateOLED();
        if (tankHasWater()) {
          Serial.println(F("[RECOVERY] Reservoir refilled -> resuming."));
          enterState(MONITORING);
        }
      }
      break;
  }
}

// ============================================================
// State helpers
// ============================================================
void enterState(SystemState s) {
  state        = s;
  stateStartMs = millis();
  lastReadMs   = 0;                  // force an immediate read on entry
  switch (s) {
    case MONITORING: g_pumpStatus = "OFF";    break;
    case WATERING:   g_pumpStatus = "RUN";    break;
    case COOLDOWN:   g_pumpStatus = "COOL";   break;
    case TANK_EMPTY: g_pumpStatus = "LOCKED"; break;
  }
}

void startWatering() {
  Serial.println(F("[AUTOMATION] Soil dry + tank OK -> watering."));
  setPump(true);
  enterState(WATERING);
}

// ============================================================
// Sensors
// ============================================================
void sampleSensors() {
  int spread = 0;
  bool connected = soilSensorConnected();   // active pull-up probe BEFORE reading
  g_soil = readSoilAveraged(&spread);

  // FAULT if the pin is floating (sensor unplugged), the reading is outside the
  // plausible band, or the samples jitter too much (partial/loose connection).
  g_soilFault = !connected                 ||
                (g_soil < SOIL_FAULT_LOW)  ||
                (g_soil > SOIL_FAULT_HIGH) ||
                (spread > SOIL_NOISE_MAX);

  if (g_soilFault) {
    g_soilPct    = 0;
    g_soilStatus = "FAULT";
  } else {
    // Map raw -> %, clamped to 0..100. (DRY endpoint is the higher raw value.)
    g_soilPct = constrain(map(g_soil, SOIL_RAW_DRY, SOIL_RAW_WET, 0, 100), 0, 100);
    g_soilStatus = (g_soil >= SOIL_DRY_THRESHOLD) ? "DRY"
                 : (g_soil <= SOIL_WET_THRESHOLD) ? "WET"
                                                  : "MID";
  }

  uint8_t distValid = 0;
  int     distSpread = 0;
  g_dist = readDistanceMedian(&distValid, &distSpread);

  // Ultrasonic FAULT: too few valid echoes, or echoes that don't agree.
  // (A disconnected/failed HC-SR04 produces exactly this.)
  g_tankFault = (distValid < DIST_MIN_VALID) || (distSpread > DIST_SPREAD_MAX);
  if (g_tankFault) {
    g_dist    = -1;             // don't trust the median
    g_tankPct = -1;            // level unknown
  } else {
    // Nearer water surface (smaller distance) = fuller tank.
    g_tankPct = constrain(map(g_dist, EMPTY_TANK_CM, TANK_FULL_CM, 0, 100), 0, 100);
  }
}

// Detects an unplugged soil sensor. Briefly enables the pin's internal pull-up:
// a real (powered, driven) sensor output holds its own value, but a floating pin
// (disconnected AOUT) is dragged up toward VCC. Restores the pin to plain INPUT.
bool soilSensorConnected() {
  pinMode(SOIL_PIN, INPUT_PULLUP);
  delay(5);                                 // let the weak pull-up settle
  int pulled = analogRead(SOIL_PIN);
  pinMode(SOIL_PIN, INPUT);                 // back to high-impedance for real reads
  delay(5);
  return pulled < SOIL_DISCONNECT;          // dragged high -> nothing connected
}

// Reads the soil sensor several times; returns the average and reports the
// sample spread (max-min) via *spread, used to flag an unstable/floating pin.
int readSoilAveraged(int* spread) {
  int mn = 1023, mx = 0;
  long sum = 0;
  for (uint8_t i = 0; i < SOIL_SAMPLES; i++) {
    int v = analogRead(SOIL_PIN);
    sum += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    delay(5);
  }
  *spread = mx - mn;
  return (int)(sum / SOIL_SAMPLES);
}

// One ping. Returns distance in cm, or -1 if the reading is invalid.
int readDistanceOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long dur = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (dur == 0) return -1;                       // timeout / no echo
  int cm = (int)(dur * 0.0343 / 2.0);
  if (cm < DIST_MIN_CM || cm > DIST_MAX_CM) return -1;   // out of range
  return cm;
}

// Median of several pings; ignores invalid reads. Returns -1 if all fail.
// Also reports how many pings were valid (*validCount) and the spread of the
// valid pings (*spread, cm) so the caller can detect a disconnected/noisy sensor.
int readDistanceMedian(uint8_t* validCount, int* spread) {
  int vals[DIST_SAMPLES];
  uint8_t n = 0;
  for (uint8_t i = 0; i < DIST_SAMPLES; i++) {
    int d = readDistanceOnce();
    if (d > 0) vals[n++] = d;
    delay(10);
  }
  *validCount = n;
  if (n == 0) { *spread = 0; return -1; }

  // insertion sort (tiny array)
  for (uint8_t i = 1; i < n; i++) {
    int key = vals[i];
    int j = i - 1;
    while (j >= 0 && vals[j] > key) { vals[j + 1] = vals[j]; j--; }
    vals[j + 1] = key;
  }
  *spread = vals[n - 1] - vals[0];   // max - min (array now sorted)
  return vals[n / 2];
}

// FAIL-SAFE core rule: a failed read (-1) is treated as "no water",
// so the pump stays OFF if the ultrasonic sensor disconnects or misreads.
bool tankHasWater() {
  if (g_tankFault || g_dist < 0) return false;   // sensor fault => assume empty
  return g_dist < EMPTY_TANK_CM;
}

// ============================================================
// Actuator
// ============================================================
void setPump(bool on) {
  digitalWrite(RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
}

// ============================================================
// Output
// ============================================================
void logStatus() {
  Serial.print(F("[STATUS] Soil="));
  Serial.print(g_soil);
  Serial.print(F(" ("));
  Serial.print(g_soilPct);
  Serial.print(F("% "));
  Serial.print(g_soilStatus);
  Serial.print(F(")  Tank="));
  if (g_tankFault) Serial.print(F("ERR"));
  else { Serial.print(g_tankPct); Serial.print(F("%(")); Serial.print(g_dist); Serial.print(F("cm)")); }
  Serial.print(F("  Pump="));
  Serial.println(g_pumpStatus);
}

void updateOLED() {
  // U8g2 uses BASELINE y-coordinates for text (y = bottom of the glyphs).
  // Two rows in the lower band, moved DOWN to clear the top-edge streak line.
  //   Row 1 (baseline 52): soil bar (left) + pump ON/OFF (right)
  //   Row 2 (baseline 62): tank level
  display.clearBuffer();
  display.setFont(u8g2_font_5x8_tf);

  // Pump shown as physical state: ON only while actually pumping, else OFF.
  const char* pumpTxt = (state == WATERING) ? "ON" : "OFF";

  // ---- Row 1: soil % (left) + pump (right) ------------------------
  // Moved up a row (baseline 44) so the fixed streak falls in the gap between
  // this row and the tank row below, instead of on the soil line.
  display.setCursor(0, 44);
  display.print(F("Soil:"));
  if (g_soilFault) {
    display.print(F("FAULT!"));                     // reading not trusted
  } else {
    display.print(g_soilPct);
    display.print(F("%"));
  }
  display.setCursor(80, 44);                         // pump on the right, same line
  display.print(F("Pump:"));
  display.print(pumpTxt);

  // ---- Row 2: tank ------------------------------------------------
  display.setCursor(0, 62);
  display.print(F("Tank: "));
  if (g_tankFault) display.print(F("SENSOR ERR"));
  else { display.print(g_tankPct); display.print(F("%")); }

  display.sendBuffer();
}