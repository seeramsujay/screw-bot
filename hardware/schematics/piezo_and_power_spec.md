# Analog Piezo Conditioning & Power Distribution Specification

## 1. Differential Piezo Signal-Conditioning (4 Channels)
- **Channels:** `BIN_1` (GPIO 11), `BIN_2` (GPIO 12), `BIN_3` (GPIO 13), `CHASSIS_REF` (GPIO 14).
- **Mechanical Mount:** Support each 27 mm piezo disc solely by its outer brass rim inside a PETG bezel on the dry underside of the 45 deg bin baffle.
- **Per-Channel Front-End:**
  1. `1 MOhm` bleed resistor across piezo leads (prevents static DC buildup).
  2. `10 kOhm` series current-limiting resistor.
  3. `BAT54S` dual Schottky clamp to `3.3V` and `GND` (clamps 20-100 V impact spikes).
  4. `LM324` / `TLV2772` non-inverting Schmitt trigger comparator.
  5. `74HC123` dual monostable one-shot (`T = 0.45 * R * C ~ 65 ms`) to mask mechanical bounce.

## 2. Power Distribution (`<= 98 mm` Rear Deck)
- **Battery:** 7.4V 2S 2200mAh LiPo -> Master Toggle Switch -> 10A Blade Fuse.
- **Motor Rail (7.4V Raw):** `TB6612FNG` drive motors + 6V/80 RPM magnetic drum gearmotor.
- **Logic/Camera Rail (5.0V, 3A UBEC):** ESP32-S3-CAM + polarized LED ring + 3V coin vibrator (via N-MOSFET).
- **Analog/IMU Rail (3.3V LDO):** MPU6050 IMU + `LM324` + `74HC123`.
