# Arduino-Based Plant Irrigation System

An automatic, sensor-driven plant watering system for Arduino (Uno / Nano / Pro Mini).
It reads soil moisture, checks the water reservoir level, and drives a pump through a
relay — with a live OLED status display and safety logic that protects the pump.

The firmware is written as a **non-blocking state machine** and is built to **fail safe**:
if the water-level sensor disconnects or misreads, the pump is locked off rather than
allowed to run dry.

---

## Features

- **Automatic watering** based on a calibrated soil-moisture threshold.
- **Reservoir protection** — pump is blocked when the tank is empty *or* when the
  ultrasonic sensor returns an invalid reading (fail-safe, not fail-open).
- **Non-blocking control loop** (`millis()` state machine) — the tank level is
  re-checked every 500 ms *while pumping*, so a burst stops the instant the tank runs low.
- **Noise rejection** — median-filtered distance reads and averaged soil reads.
- **Live OLED dashboard** — soil value/state, tank distance (or `SENSOR ERR`), pump state.
- **Hardware watchdog** (AVR) — auto-recovers from any firmware lock-up.
- **RAM-friendly** — no `String` objects; string literals kept in flash via `F()`.
- **One-line relay polarity switch** for active-low vs active-high relay boards.

---

## Hardware / Bill of Materials

| Component | Notes |
|---|---|
| Arduino Uno / Nano / Pro Mini | ATmega328P-class board |
| Capacitive soil moisture sensor | Preferred over resistive (no corrosion) |
| HC-SR04 ultrasonic sensor | Measures water level from the top of the reservoir |
| 5V relay module | Most cheap modules are **active-low** |
| 5V water pump | Submersible or inline, sized to your relay/supply |
| SH1106 1.3" OLED (I2C) | Address `0x3C` (0.96" SSD1306 also works — see note) |
| External 5V supply for the pump | Do **not** power the pump from the Arduino 5V pin |

> Power note: drive the pump from a separate 5V supply and share a common ground
> with the Arduino. Add a flyback diode across the pump if your relay module doesn't
> already include one.

---

## Wiring

| Signal | Arduino Pin |
|---|---|
| Relay IN | D2 |
| Ultrasonic TRIG | D3 |
| Ultrasonic ECHO | D4 |
| Soil sensor (analog out) | A0 |
| OLED SDA | A4 (Uno/Nano) |
| OLED SCK / SCL | A5 (Uno/Nano) — 1.3" boards often label this pin `SCK` |

See [`docs/WIRING.md`](docs/WIRING.md) for the full pin map and notes.

---

## Getting Started

1. Install the Arduino IDE (or `arduino-cli`).
2. Install the required libraries (Library Manager):
   - **U8g2** by oliver (drives the 1.3" SH1106 OLED; handles the panel's
     vertical/column offset that the Adafruit driver got wrong)
   - (`Wire` ships with the IDE)

   > If the **top of the screen is blank** after uploading, your panel uses a
   > different offset profile. In `smart_irrigation.ino`, comment the
   > `U8G2_SH1106_128X64_NONAME_F_HW_I2C` line and uncomment one of the
   > alternates (`WINSTAR`, then `VCOMH0`) just below it, then re-upload.
3. Open `smart_irrigation/smart_irrigation.ino`.
4. Select your board and port, then **Upload**.
5. Open the Serial Monitor at **9600 baud** to watch the readings.

---

## Calibration

All tuning values live at the top of the sketch:

| Constant | Meaning | How to set it |
|---|---|---|
| `SOIL_DRY_THRESHOLD` | `>=` this raw value → soil is DRY → start watering | Read the raw value in dry soil |
| `SOIL_WET_THRESHOLD` | `<=` this raw value → soil is WET (hysteresis band) | Read the raw value in wet soil |
| `EMPTY_TANK_CM` | `>=` this distance → reservoir empty → lock pump | Mount sensor at tank top; set just above your dry line |
| `PUMP_RUN_MS` | Length of one watering burst | Start at 5 s, tune to your pump/soil |
| `COOLDOWN_MS` | Rest after a burst before the next check | Longer = less over-watering |

> **Capacitive sensors read HIGHER when drier.** If yours behaves the opposite way,
> swap the comparison logic or your thresholds accordingly.

---

## How It Works (State Machine)

```
        +-------------+   soil dry & tank OK    +-----------+
        | MONITORING  | ----------------------> | WATERING  |
        +-------------+                          +-----------+
           ^   |  tank empty / sensor fault           |  burst done
           |   +--------------------+                 v
           |                        v            +-----------+
           |                  +-------------+     | COOLDOWN  |
           +----------------- | TANK_EMPTY  |     +-----------+
              tank refilled   +-------------+           |
                                                        | rest done
                                                        v
                                                  (back to MONITORING)
```

- **MONITORING** — sample sensors, decide whether to water.
- **WATERING** — pump on; re-check the tank every 500 ms; stop on time or if it runs low.
- **COOLDOWN** — pump off; wait before the next watering decision.
- **TANK_EMPTY** — pump locked; wait for refill.

---

## Roadmap

- ESP32 port with WiFi + MQTT/ThingSpeak telemetry.
- OTA firmware updates.
- Multi-zone watering (several soil sensors + pumps/valves).
- Optional battery + deep-sleep operation.

---

## License

MIT — see [`LICENSE`](LICENSE).
