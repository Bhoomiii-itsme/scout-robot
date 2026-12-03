# ESP-NOW radio bridge (two ESP32 boards) with OLED link status

`scout_espnow_bridge/scout_espnow_bridge.ino` turns an ESP32 into a USB-serial <-> ESP-NOW bridge.
Flash the **same sketch on both boards**: one goes on the operator laptop's USB, one on a Jetson USB port.
The robot's motor ESP32 (Jetson UART `/dev/ttyTHS0`) is a different board: don't flash it, and
`radio_link` refuses to open `ttyTHS*`.

## OLED wiring (same on both boards)

0.96" SSD1306 128x64 I2C module, 4 pins. Check the labels printed on your module: some read
`GND VCC SCL SDA`, others `VCC GND SCL SDA`.

| OLED pin | Classic ESP32 DevKit (WROOM-32) | ESP32-C3 / S3 board |
|----------|---------------------------------|---------------------|
| VCC      | 3V3                             | 3V3                 |
| GND      | GND                             | GND                 |
| SDA      | GPIO21                          | GPIO8               |
| SCL      | GPIO22                          | GPIO9               |

Use 3.3 V, not 5 V/VIN. The sketch tries I2C address 0x3C, then 0x3D. Without a screen the bridge works as before
(it keeps checking every 5 s, so you can plug the screen in later). Screen upside down: set `OLED_FLIP 1`.

## What the screen shows

```
ROBOT (Jetson)     c1E      <- role (worked out from traffic), Wi-Fi channel, E = encrypted
--------------------------
CONNECTED                   <- or LINK LOST (blinking) / SEARCHING ...
Peer ..A1:B2:C3     .ill    <- partner's MAC (last 3 bytes), signal bars
RSSI -57dBm  0.4s           <- signal and age of the last packet from the partner
--------------------------
Motors: LOCKED     USB ok   <- motor lock from the robot's status line; host talking on USB
```

* Once paired, the boards exchange a small encrypted heartbeat every second, so CONNECTED is real even when no
  data flows. No packet for 3 s gives LINK LOST. Heartbeats never reach the serial port.
* Role and motor lock are read from the robot's status line (`S .. L1 ..`): the Jetson board sees it going out
  (ROBOT), the laptop board sees it coming in (LAPTOP). Until `radio_link` runs on the Jetson, both show
  `SCOUT radio` and `Motors: ?`. The screen only displays the lock: `radio_link` still refuses motion
  commands while the motors are locked.

## Flashing

1. Arduino IDE 2 with the **esp32 by Espressif** core. Library Manager: install **Adafruit SSD1306**
   (say yes to installing **Adafruit GFX Library** with it).
2. Copy `scout_espnow_bridge/secrets.example.h` to `scout_espnow_bridge/secrets.h` and put your own `SCOUT_PAIR_KEY`,
   `SCOUT_PMK` and `SCOUT_LMK` there (PMK/LMK exactly 16 characters each); use the same file for both boards.
   `secrets.h` is git-ignored, so the keys never reach the repo. Without it the sketch builds with placeholder keys and warns.
3. Flash both boards (115200 baud). Power both: they pair by themselves within a few seconds and remember it.
   Serial Monitor shows `#OLED found at 0x3C`, `#READY ...` and then `#PAIRED <mac> (encrypted)`.
4. Robot: `bash debug/run_radio_link.sh start` (port `auto` finds the USB ESP32).
   Laptop: open the operator site in Chrome/Edge, **Connect radio**, pick the ESP32's port.

Serial commands for troubleshooting: `#MAC`, `#STATUS`, `#UNPAIR`.
Range: tens of metres indoors (walls matter). For more, use boards with an external antenna or set
`LONG_RANGE 1` on both boards. Packets are at most 250 bytes; the robot splits long captions into
`C ...` + `+ ...` lines, and the site joins them again.

Screen blank: check SDA/SCL are not swapped and VCC is on 3V3. Garbage column on the right edge: the module is an
SH1106 (usually 1.3"), not an SSD1306.
