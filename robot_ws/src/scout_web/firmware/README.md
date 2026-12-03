# ESP-NOW radio bridge (two ESP32 boards)

`scout_espnow_bridge/scout_espnow_bridge.ino` turns an ESP32 into a USB-serial <-> ESP-NOW bridge.
Flash the **same sketch on both boards**: one goes on the operator laptop's USB, one on a Jetson USB port.
The robot's motor ESP32 (Jetson UART `/dev/ttyTHS0`) is a different board: don't flash it, and
`radio_link` refuses to open `ttyTHS*`.

1. Arduino IDE 2 with the **esp32 by Espressif** core (tested to compile with 3.3.12 for ESP32, ESP32-S3, ESP32-C3).
2. In the sketch, change `PAIR_KEY`, `PMK` and `LMK` (16 characters each) to your own values; keep them the same on both boards.
3. Flash both boards (115200 baud). Power both: they pair by themselves within a few seconds and remember it.
   Serial Monitor shows `#READY ...` and then `#PAIRED <mac> (encrypted)`.
4. Robot: `bash debug/run_radio_link.sh start` (port `auto` finds the USB ESP32).
   Laptop: open the operator site in Chrome/Edge, **Connect radio**, pick the ESP32's port.

Serial commands for troubleshooting: `#MAC`, `#STATUS`, `#UNPAIR`.
Range: tens of metres indoors (walls matter). For more, use boards with an external antenna or set
`LONG_RANGE 1` on both boards. Packets are at most 250 bytes; the robot splits long captions into
`C ...` + `+ ...` lines, and the site joins them again.
