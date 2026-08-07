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
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#if defined(__AVR__)
  #include <avr/wdt.h>          // Hardware watchdog (AVR only)
#endif

// ---------------- OLED ----------------
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define SCREEN_ADDRESS 0x3C
Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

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
const int EMPTY_TANK_CM      = 30;    // >= this distance -> reservoir empty

// Percentage mapping endpoints. Calibrate for YOUR sensor:
//   SOIL_RAW_DRY = raw reading with the probe in dry air / bone-dry soil (-> 0%)
//   SOIL_RAW_WET = raw reading with the probe in a glass of water     (-> 100%)
// Read the raw value on the Serial Monitor in each condition and set these.
const int SOIL_RAW_DRY = 620;         // raw at  0% moisture (driest)
const int SOIL_RAW_WET = 300;         // raw at 100% moisture (wettest)

// ---------------- Timing (non-blocking) ----------------
const unsigned long READ_INTERVAL_MS = 2000;    // sample + refresh cadence
const unsigned long PUMP_RUN_MS      = 5000;    // one watering burst
const unsigned long COOLDOWN_MS      = 10000;   // rest after a burst
const unsigned long WATER_POLL_MS    = 500;     // tank re-check rate while pumping
const unsigned long DISPLAY_REINIT_MS = 300000UL; // 5 min: re-init OLED to clear latched row artifacts

// ---------------- Ultrasonic ----------------
const unsigned long ECHO_TIMEOUT_US = 30000UL;  // ~5 m ceiling; 0 = timeout
const int     DIST_MIN_CM  = 2;                 // HC-SR04 min reliable range
const int     DIST_MAX_CM  = 400;               // HC-SR04 max reliable range
const uint8_t DIST_SAMPLES = 5;
const uint8_t SOIL_SAMPLES = 5;

// ---------------- State machine ----------------
enum SystemState { MONITORING, WATERING, COOLDOWN, TANK_EMPTY };
SystemState state = MONITORING;

unsigned long lastReadMs    = 0;
unsigned long stateStartMs  = 0;
unsigned long lastDispInitMs = 0;   // last OLED re-init (artifact flush)

// Cached readings (shared by logic, logging and display)
int         g_soil       = 0;
int         g_soilPct     = 0;      // soil moisture as 0..100 %
int         g_dist       = -1;      // -1 => invalid/failed read
const char* g_soilStatus = "?";
const char* g_pumpStatus = "OFF";

// ============================================================
void setup() {
  Serial.begin(9600);

  pinMode(RELAY_PIN, OUTPUT);
  pinMode(TRIG_PIN,  OUTPUT);
  pinMode(ECHO_PIN,  INPUT);

  setPump(false);                    // FAIL-SAFE: pump off before anything else

  if (!display.begin(SCREEN_ADDRESS, true)) {
    Serial.println(F("[ERROR] SH1106 not found. Check wiring/address."));
    for (;;) { }                     // halt: nothing useful without a screen
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(0, 10);
  display.println(F("SYSTEM BOOTING..."));
  display.println(F("Smart Irrigation"));
  display.display();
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

  // Periodically re-initialise the OLED. On these reset-less SH1106 modules
  // a noisy/loose I2C line can latch a stray row; re-sending the init sequence
  // clears it. One brief refresh every few minutes is imperceptible.
  if (now - lastDispInitMs >= DISPLAY_REINIT_MS) {
    lastDispInitMs = now;
    display.begin(SCREEN_ADDRESS, true);
    display.setTextSize(1);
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
  g_soil = readSoilAveraged();
  // Map raw -> %, clamped to 0..100. (DRY endpoint is the higher raw value.)
  g_soilPct = constrain(map(g_soil, SOIL_RAW_DRY, SOIL_RAW_WET, 0, 100), 0, 100);
  g_dist = readDistanceMedian();
  g_soilStatus = (g_soil >= SOIL_DRY_THRESHOLD) ? "DRY"
               : (g_soil <= SOIL_WET_THRESHOLD) ? "WET"
                                                : "MID";
}

int readSoilAveraged() {
  long sum = 0;
  for (uint8_t i = 0; i < SOIL_SAMPLES; i++) {
    sum += analogRead(SOIL_PIN);
    delay(5);
  }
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
int readDistanceMedian() {
  int vals[DIST_SAMPLES];
  uint8_t n = 0;
  for (uint8_t i = 0; i < DIST_SAMPLES; i++) {
    int d = readDistanceOnce();
    if (d > 0) vals[n++] = d;
    delay(10);
  }
  if (n == 0) return -1;

  // insertion sort (tiny array)
  for (uint8_t i = 1; i < n; i++) {
    int key = vals[i];
    int j = i - 1;
    while (j >= 0 && vals[j] > key) { vals[j + 1] = vals[j]; j--; }
    vals[j + 1] = key;
  }
  return vals[n / 2];
}

// FAIL-SAFE core rule: a failed read (-1) is treated as "no water",
// so the pump stays OFF if the ultrasonic sensor disconnects or misreads.
bool tankHasWater() {
  if (g_dist < 0) return false;                  // sensor fault => assume empty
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
  if (g_dist < 0) Serial.print(F("ERR"));
  else { Serial.print(g_dist); Serial.print(F("cm")); }
  Serial.print(F("  Pump="));
  Serial.println(g_pumpStatus);
}

void updateOLED() {
  display.clearDisplay();
  display.setTextSize(1);

  // ---- Header bar (filled) ----------------------------------------
  // A solid bar can't be clipped by the panel's top edge, and it reads
  // cleaner than a plain-text title on these 1.3" SH1106 modules.
  display.fillRect(0, 0, SCREEN_WIDTH, 13, SH110X_WHITE);
  display.setTextColor(SH110X_BLACK);
  display.setCursor(4, 3);
  display.print(F("SMART IRRIGATION"));

  // ---- Body: keep rows clear of the top/bottom edges --------------
  display.setTextColor(SH110X_WHITE);

  // Soil moisture as a proportional bar: "Soil: [====   ] DRY"
  const int barX = 34, barY = 20, barW = 62, barH = 8;
  display.setCursor(0, barY);
  display.print(F("Soil:"));
  display.drawRect(barX, barY, barW, barH, SH110X_WHITE);          // outline
  int fillW = (int)((long)(barW - 2) * g_soilPct / 100);           // 0..(barW-2)
  if (fillW > 0) display.fillRect(barX + 1, barY + 1, fillW, barH - 2, SH110X_WHITE);
  display.setCursor(barX + barW + 4, barY);
  display.print(g_soilStatus);

  display.setCursor(0, 34);
  display.print(F("Tank: "));
  if (g_dist < 0) display.print(F("SENSOR ERR"));
  else { display.print(g_dist); display.print(F(" cm")); }

  display.setCursor(0, 48);
  display.print(F("Pump: "));
  display.print(g_pumpStatus);

  display.display();
}