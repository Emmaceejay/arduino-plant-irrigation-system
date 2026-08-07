# Wiring Guide

## Pin Map (Arduino Uno / Nano)

| Module | Module Pin | Arduino Pin | Notes |
|---|---|---|---|
| Relay module | IN | D2 | Active-low on most cheap boards |
| Relay module | VCC | 5V | |
| Relay module | GND | GND | |
| HC-SR04 | TRIG | D3 | |
| HC-SR04 | ECHO | D4 | 5V logic; add a divider if using a 3.3V board |
| HC-SR04 | VCC | 5V | |
| HC-SR04 | GND | GND | |
| Soil sensor | AOUT | A0 | Analog output |
| Soil sensor | VCC | 5V (or 3.3V) | Match your sensor's rating |
| Soil sensor | GND | GND | |
| OLED SH1106 (1.3") | SDA | A4 | I2C data |
| OLED SH1106 (1.3") | SCK / SCL | A5 | I2C clock (many 1.3" boards silk-print this pin as **SCK** — it is the same as SCL) |
| OLED SH1106 (1.3") | VCC | 3.3V/5V | Check your module |
| OLED SH1106 (1.3") | GND | GND | |

> **Display controller:** The common 1.3" I2C OLED (silk: `1.30" IIC`, `GME12864`)
> uses the **SH1106** controller, *not* the SSD1306 used by 0.96" modules. The
> sketch uses the `Adafruit_SH110X` library for this reason. Driving an SH1106
> with SSD1306 code produces scrambled "static" on screen. If you have a genuine
> 0.96" SSD1306, switch the includes/driver back to `Adafruit_SSD1306`.

## Pump Power

- Power the **pump from a separate 5V supply**, not the Arduino's 5V pin — pump
  inrush current can brown out the microcontroller and reset it.
- Tie the pump supply ground and the Arduino ground **together** (common ground).
- If your relay module does not already include a flyback/snubber, add a diode
  across the pump terminals (cathode to +) to protect the relay contacts.

## Mounting the Ultrasonic Sensor

- Mount the HC-SR04 at the **top** of the reservoir, facing straight down at the
  water surface.
- Keep it clear of the fill stream and tank walls to avoid false echoes.
- Measure the distance to the *lowest safe water level*; set `EMPTY_TANK_CM`
  slightly below that so the pump locks out before the tank truly empties.

## Relay Polarity

If the pump runs when it should be off (or vice-versa), your relay is the opposite
polarity. In the sketch, swap:

```cpp
const uint8_t RELAY_ON  = LOW;
const uint8_t RELAY_OFF = HIGH;
```

to:

```cpp
const uint8_t RELAY_ON  = HIGH;
const uint8_t RELAY_OFF = LOW;
```
