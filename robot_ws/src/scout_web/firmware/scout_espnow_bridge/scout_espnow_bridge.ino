/*
  Scout ESP-NOW bridge: USB serial <-> ESP-NOW, one text line = one radio packet,
  with an optional 0.96" SSD1306 OLED (128x64, I2C) that shows the link status.

  Flash the SAME sketch on both ESP32 boards:
    * board 1 on the operator laptop's USB  (the website talks to it with Web Serial)
    * board 2 on a Jetson USB port          (the ROS node scout_web/radio_link talks to it)
  The robot's motor ESP32 (on the Jetson UART /dev/ttyTHS0) is a different board: do not flash it.

  Pairing is automatic: on first boot each board broadcasts a hello with PAIR_KEY; two boards with the
  same key pair with each other and remember it (flash). After that, data goes only to the paired board,
  encrypted if ENCRYPT is 1. Type "#UNPAIR" on the serial monitor to forget the partner.
  Once paired, each board sends a tiny encrypted heartbeat every second, so the link status is known even
  when nobody is sending data (the heartbeat never reaches the host's serial port).

  OLED (optional: the bridge works the same without it). Wiring, 3.3 V only:
      OLED VCC -> ESP32 3V3     OLED GND -> ESP32 GND
      OLED SDA -> GPIO21        OLED SCL -> GPIO22      (classic ESP32 DevKit; C3/S3: see OLED_SDA/OLED_SCL)
  The screen shows: CONNECTED / LINK LOST / SEARCHING, this board's role (ROBOT = Jetson side, LAPTOP =
  operator side, worked out from the traffic), the partner's MAC, RSSI and age of the last packet, and the
  robot's motor lock as reported in the robot's status line ("S .. L1 .."). The board only DISPLAYS the
  lock: it never changes it, and the robot's radio_link node still refuses motion while motors are locked.
  Libraries (Arduino Library Manager): "Adafruit SSD1306" and "Adafruit GFX Library".

  Serial (115200 baud), lines end with '\n':
    host -> board : any line          -> sent to the partner (max 248 bytes)
                    "#MAC"            -> prints this board's MAC and the partner's
                    "#UNPAIR"         -> forgets the partner and starts pairing again
                    "#STATUS"         -> prints pairing / link state
    board -> host : partner's lines as they arrive
                    "#..." lines are the board's own notices (#READY, #PAIRED, #RSSI -57, #LINK lost/ok, #ERR ...)
  The Scout software ignores any line without its own checksum, so the '#' notices never become commands.

  Built for Arduino-ESP32 core 3.3 (ESP-IDF 5.5); also compiles on cores 2.x/3.0-3.2.
*/
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ======================= settings: keep them IDENTICAL on both boards =======================
#define WIFI_CHANNEL   1                 // 1..13; both boards must use the same channel
#define ENCRYPT        1                 // 1 = encrypt data after pairing (CCMP)
#define LONG_RANGE     0                 // 1 = ESP-NOW Long Range mode (both boards!): further, slower
// Keys live in secrets.h (git-ignored; copy secrets.example.h). Boards pair only with the same PAIR_KEY;
// PMK and LMK are exactly 16 characters each, same on both boards.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "secrets.h missing: using placeholder keys (copy secrets.example.h to secrets.h)"
#define SCOUT_PAIR_KEY "scout-pair-1"
#define SCOUT_PMK "Scout-PMK-change"
#define SCOUT_LMK "Scout-LMK-change"
#endif
#define PAIR_KEY SCOUT_PAIR_KEY
static const char PMK[17] = SCOUT_PMK;
static const char LMK[17] = SCOUT_LMK;
#define SERIAL_BAUD    115200
// ---------------------------------------------------------------------------- OLED (per board is fine)
#define OLED_ENABLE    1                 // 0 = no screen code at all
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32C6)
#define OLED_SDA       8                 // ESP32-C3 / S3 / C6 boards: GPIO8 = SDA, GPIO9 = SCL
#define OLED_SCL       9
#else
#define OLED_SDA       21                // classic ESP32 (DevKit / WROOM-32): GPIO21 = SDA, GPIO22 = SCL
#define OLED_SCL       22
#endif
#define OLED_FLIP      0                 // 1 = rotate the picture 180 degrees (if the screen is mounted upside down)
#define LINK_TIMEOUT_MS 3000             // no packet from the partner for this long -> "LINK LOST"
#define LOCK_STALE_MS   45000            // robot status older than this -> lock shown as "?" (status comes every 15 s)
// =============================================================================================

#define MAX_LINE 248                     // 250-byte ESP-NOW limit minus the type byte (and spare)
#define HEARTBEAT_MS 1000
static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct RxPacket { uint8_t mac[6]; uint8_t len; int8_t rssi; uint8_t data[250]; };
static QueueHandle_t rxQueue;
static Preferences prefs;
static uint8_t peer[6];
static bool paired = false;
static volatile int txFailStreak = 0;
static volatile bool txOkSeen = false;
static bool linkLost = false;
static int8_t lastRssi = 0;
static uint32_t lastRxMs = 0, lastHelloMs = 0, lastRssiMs = 0;
static char line[MAX_LINE + 2];
static size_t lineLen = 0;
static bool lineTooLong = false;

// status shown on the OLED (display only: nothing here changes how data is forwarded)
static uint32_t lastPeerMs = 0;          // any packet from the partner (data or heartbeat)
static uint32_t lastBeatMs = 0;
static uint32_t lastHostMs = 0;          // last line from this board's USB host
static uint32_t rxCount = 0, txCount = 0;
static char role = '?';                  // 'R' = robot (Jetson) side, 'L' = laptop side, '?' = not known yet
static char motorLock = '?';             // '1' locked, '0' unlocked, '?' unknown (from the robot's "S" status line)
static uint32_t lockMs = 0;

static String macStr(const uint8_t *m) {
  char b[18];
  snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(b);
}

// ------------------------------------------------------------------ robot status sniffing (display only)
// Robot status line: "S <seq> L<0|1> G.. F.. M.. ...*XX". Sent by the Jetson host (-> we are ROBOT) or
// received over the radio (-> we are LAPTOP). Only the L token is read.
static void noteStatusLine(const uint8_t *s, size_t n, bool fromHost) {
  if (n < 6 || s[0] != 'S' || s[1] != ' ') return;
  for (size_t i = 2; i + 2 < n; i++) {
    if (s[i] == ' ' && s[i + 1] == 'L' && (s[i + 2] == '0' || s[i + 2] == '1')) {
      motorLock = (char)s[i + 2];
      lockMs = millis();
      role = fromHost ? 'R' : 'L';
      return;
    }
  }
}

// ------------------------------------------------------------------ ESP-NOW callbacks
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *mac = info->src_addr;
  int8_t rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  int8_t rssi = 0;
#endif
  if (len <= 0 || len > 250) return;
  RxPacket p;
  memcpy(p.mac, mac, 6);
  p.len = (uint8_t)len;
  p.rssi = rssi;
  memcpy(p.data, data, len);
  xQueueSend(rxQueue, &p, 0);   // never block the Wi-Fi task (drop if the queue is full)
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void onSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
  const uint8_t *mac = info->des_addr;
#else
static void onSent(const uint8_t *mac, esp_now_send_status_t status) {
#endif
  if (memcmp(mac, BCAST, 6) == 0) return;
  if (status == ESP_NOW_SEND_SUCCESS) { txFailStreak = 0; txOkSeen = true; }
  else txFailStreak++;
}

// ------------------------------------------------------------------ peers
static bool addPeer(const uint8_t *mac, bool encrypt) {
  if (esp_now_is_peer_exist(mac)) esp_now_del_peer(mac);
  esp_now_peer_info_t pi = {};
  memcpy(pi.peer_addr, mac, 6);
  pi.channel = WIFI_CHANNEL;
  pi.ifidx = WIFI_IF_STA;
  pi.encrypt = encrypt;
  if (encrypt) memcpy(pi.lmk, LMK, 16);
  return esp_now_add_peer(&pi) == ESP_OK;
}

static void setPartner(const uint8_t *mac) {
  memcpy(peer, mac, 6);
  paired = addPeer(peer, ENCRYPT);
  prefs.putBytes("peer", peer, 6);
  lastPeerMs = millis();
  Serial.printf("#PAIRED %s%s\n", macStr(peer).c_str(), ENCRYPT ? " (encrypted)" : "");
}

static void forget() {
  if (paired && esp_now_is_peer_exist(peer)) esp_now_del_peer(peer);
  paired = false;
  lastPeerMs = 0;
  prefs.remove("peer");
  Serial.println("#UNPAIRED: pairing again");
}

// pairing packets are broadcast, unencrypted: 'H' + key  /  'A' + target MAC (6 bytes) + key
static void sendHello() {
  uint8_t b[64];
  size_t k = strlen(PAIR_KEY);
  b[0] = 'H';
  memcpy(b + 1, PAIR_KEY, k);
  esp_now_send(BCAST, b, 1 + k);
}

static void sendAck(const uint8_t *to) {
  uint8_t b[64];
  size_t k = strlen(PAIR_KEY);
  b[0] = 'A';
  memcpy(b + 1, to, 6);
  memcpy(b + 7, PAIR_KEY, k);
  esp_now_send(BCAST, b, 7 + k);
}

// heartbeat, unicast to the partner (encrypted like data): 'P' + role + motor lock
static void sendBeat() {
  char lock = (motorLock != '?' && millis() - lockMs < LOCK_STALE_MS) ? motorLock : '?';
  uint8_t b[3] = {'P', (uint8_t)role, (uint8_t)lock};
  esp_now_send(peer, b, sizeof(b));
}

static bool keyMatches(const uint8_t *d, int len) {
  size_t k = strlen(PAIR_KEY);
  return (size_t)len == k && memcmp(d, PAIR_KEY, k) == 0;
}

static void handlePacket(const RxPacket &p) {
  uint8_t myMac[6];
  WiFi.macAddress(myMac);
  char type = (char)p.data[0];
  bool fromPeer = paired && memcmp(p.mac, peer, 6) == 0;
  if (fromPeer) { lastPeerMs = millis(); if (p.rssi) lastRssi = p.rssi; }
  if (type == 'H' && keyMatches(p.data + 1, p.len - 1)) {
    // a board with our key is looking for a partner: accept it if we are free or it IS our partner
    if (!paired || memcmp(p.mac, peer, 6) == 0) {
      if (!paired) setPartner(p.mac);
      sendAck(p.mac);
    }
  } else if (type == 'A' && p.len > 7 && memcmp(p.data + 1, myMac, 6) == 0 && keyMatches(p.data + 7, p.len - 7)) {
    if (!paired || memcmp(p.mac, peer, 6) != 0) setPartner(p.mac);
  } else if (type == 'D' && fromPeer) {
    Serial.write(p.data + 1, p.len - 1);
    Serial.write('\n');
    lastRxMs = millis();
    rxCount++;
    noteStatusLine(p.data + 1, p.len - 1, false);
  } else if (type == 'P' && fromPeer && p.len >= 3) {
    // partner's heartbeat: never forwarded to the host, only used for the screen
    char theirRole = (char)p.data[1], theirLock = (char)p.data[2];
    if (role == '?' && theirRole == 'R') role = 'L';
    if (role == '?' && theirRole == 'L') role = 'R';
    if (role == 'L' && theirRole == 'R' && (theirLock == '0' || theirLock == '1')) {
      motorLock = theirLock;            // the robot side's latest status, refreshed every second
      lockMs = millis();
    }
  }
  // anything else (other robots, other keys, unknown senders) is ignored
}

// ------------------------------------------------------------------ host commands
static void handleLine(const char *s, size_t n) {
  if (n == 0) return;
  lastHostMs = millis();
  if (s[0] == '#') {
    if (!strncmp(s, "#MAC", 4)) {
      Serial.printf("#MAC %s partner %s\n", WiFi.macAddress().c_str(), paired ? macStr(peer).c_str() : "none");
    } else if (!strncmp(s, "#UNPAIR", 7)) {
      forget();
    } else if (!strncmp(s, "#STATUS", 7)) {
      Serial.printf("#STATUS paired=%d partner=%s link=%s channel=%d long_range=%d rssi=%d\n", paired,
                    paired ? macStr(peer).c_str() : "none", linkLost ? "lost" : "ok", WIFI_CHANNEL, LONG_RANGE,
                    lastRssi);
    }
    return;
  }
  if (!paired) { Serial.println("#ERR not paired yet: is the other board powered with the same PAIR_KEY?"); return; }
  noteStatusLine((const uint8_t *)s, n, true);
  uint8_t b[250];
  b[0] = 'D';
  memcpy(b + 1, s, n);
  esp_err_t e = esp_now_send(peer, b, n + 1);
  if (e != ESP_OK) Serial.printf("#ERR send failed (%d)\n", (int)e);
  else txCount++;
}

// ------------------------------------------------------------------ OLED
#if OLED_ENABLE
static Adafruit_SSD1306 oled(128, 64, &Wire, -1);
static bool oledOk = false;
static uint8_t oledAddr = 0;
static uint32_t lastDrawMs = 0, lastProbeMs = 0;

static void oledProbe() {
  lastProbeMs = millis();
  const uint8_t addrs[2] = {0x3C, 0x3D};
  for (uint8_t a : addrs) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      if (oled.begin(SSD1306_SWITCHCAPVCC, a, true, false)) {
        oledOk = true;
        oledAddr = a;
        oled.setRotation(OLED_FLIP ? 2 : 0);
        oled.setTextColor(SSD1306_WHITE);
        oled.setTextWrap(false);
        Serial.printf("#OLED found at 0x%02X\n", a);
      }
      return;
    }
  }
}

static void ageStr(char *out, size_t n, uint32_t ms) {
  if (ms < 10000) snprintf(out, n, "%u.%us", (unsigned)(ms / 1000), (unsigned)(ms % 1000 / 100));
  else if (ms < 600000) snprintf(out, n, "%us", (unsigned)(ms / 1000));
  else snprintf(out, n, ">10m");
}

static void oledDraw(uint32_t now) {
  bool connected = paired && lastPeerMs && now - lastPeerMs < LINK_TIMEOUT_MS;
  bool blink = (now / 500) % 2;
  char buf[32], age[12];
  oled.clearDisplay();

  // header: role and channel / encryption
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print(role == 'R' ? "ROBOT (Jetson)" : role == 'L' ? "LAPTOP (operator)" : "SCOUT radio");
  snprintf(buf, sizeof(buf), "c%d%s", WIFI_CHANNEL, (ENCRYPT && paired) ? "E" : "");
  oled.setCursor(128 - 6 * strlen(buf), 0);
  oled.print(buf);
  oled.drawFastHLine(0, 10, 128, SSD1306_WHITE);

  // big state
  oled.setTextSize(2);
  oled.setCursor(0, 14);
  if (connected) {
    oled.print("CONNECTED");
  } else if (paired) {
    if (blink) oled.print("LINK LOST");
  } else {
    oled.print("SEARCHING");
    int dots = (now / 400) % 4;
    for (int i = 0; i < dots; i++) oled.fillRect(110 + i * 5, 26, 3, 3, SSD1306_WHITE);
  }

  oled.setTextSize(1);
  if (paired) {
    // partner MAC (last 3 bytes) and RSSI bars
    snprintf(buf, sizeof(buf), "Peer ..%02X:%02X:%02X", peer[3], peer[4], peer[5]);
    oled.setCursor(0, 33);
    oled.print(buf);
    int bars = !connected || lastRssi == 0 ? 0 : lastRssi > -55 ? 4 : lastRssi > -67 ? 3 : lastRssi > -78 ? 2 : 1;
    for (int i = 0; i < 4; i++) {
      int h = 2 + i * 2, x = 108 + i * 5, y = 41 - h;
      if (i < bars) oled.fillRect(x, y, 3, h, SSD1306_WHITE);
      else oled.drawFastHLine(x, 40, 3, SSD1306_WHITE);
    }
    // RSSI + last packet age
    ageStr(age, sizeof(age), lastPeerMs ? now - lastPeerMs : 0);
    if (lastRssi) snprintf(buf, sizeof(buf), "RSSI %ddBm  %s", lastRssi, lastPeerMs ? age : "-");
    else snprintf(buf, sizeof(buf), "RSSI --   last %s", lastPeerMs ? age : "-");
    oled.setCursor(0, 43);
    oled.print(buf);
  } else {
    oled.setCursor(0, 33);
    snprintf(buf, sizeof(buf), "Key: %.6s...", PAIR_KEY);   // never show the full key on screen
    oled.print(buf);
    oled.setCursor(0, 43);
    oled.print("Power the other ESP32");
  }

  // footer: motor lock (as reported by the robot) and USB host activity
  oled.drawFastHLine(0, 53, 128, SSD1306_WHITE);
  oled.setCursor(0, 56);
  bool lockKnown = motorLock != '?' && now - lockMs < LOCK_STALE_MS;
  if (!lockKnown) oled.print("Motors: ?");
  else if (motorLock == '1') oled.print("Motors: LOCKED");
  else oled.print("Motors: UNLOCKED");
  bool hostActive = lastHostMs && now - lastHostMs < 20000;
  oled.setCursor(128 - 6 * 6, 56);
  oled.print(hostActive ? "USB ok" : "USB --");
  oled.display();
}

static void oledSetup() {
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);
  oledProbe();
  if (!oledOk) Serial.println("#OLED not found (SDA/SCL wiring?), bridge runs without it");
}

static void oledLoop(uint32_t now) {
  if (!oledOk) { if (now - lastProbeMs > 5000) oledProbe(); return; }   // screen plugged in later
  if (now - lastDrawMs < 250) return;
  lastDrawMs = now;
  oledDraw(now);
}
#else
static void oledSetup() {}
static void oledLoop(uint32_t) {}
#endif

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setRxBufferSize(1024);
  rxQueue = xQueueCreate(16, sizeof(RxPacket));
  oledSetup();
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  // Radio always listening: with Wi-Fi power save on (the STA default) the radio naps between beacons and
  // misses ESP-NOW packets; on 4 Dec 2026 the link dropped even at 2 m. Full TX power stated explicitly.
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_max_tx_power(80);               // 80 x 0.25 dBm = 20 dBm (the maximum)
#if LONG_RANGE
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
#endif
  esp_wifi_set_promiscuous(true);              // allowed to change channel while not connected
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  if (esp_now_init() != ESP_OK) {
    Serial.println("#ERR esp_now_init failed");
    delay(2000);
    ESP.restart();
  }
  esp_now_set_pmk((const uint8_t *)PMK);
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  addPeer(BCAST, false);

  prefs.begin("scoutnow", false);
  if (prefs.getBytes("peer", peer, 6) == 6) paired = addPeer(peer, ENCRYPT);
  Serial.printf("#READY scout-espnow mac %s channel %d partner %s\n", WiFi.macAddress().c_str(), WIFI_CHANNEL,
                paired ? macStr(peer).c_str() : "none (pairing)");
  if (paired) sendHello();                     // lets a partner that was re-flashed find us again
}

void loop() {
  // 1. serial -> radio, line by line
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!lineTooLong) handleLine(line, lineLen);
      else Serial.println("#ERR line longer than 248 bytes dropped");
      lineLen = 0;
      lineTooLong = false;
    } else if (lineLen < MAX_LINE) {
      line[lineLen++] = c;
    } else {
      lineTooLong = true;
    }
  }
  // 2. radio -> serial
  RxPacket p;
  while (xQueueReceive(rxQueue, &p, 0) == pdTRUE) handlePacket(p);
  // 3. pairing hello while alone, heartbeat once paired
  uint32_t now = millis();
  if (!paired && now - lastHelloMs > 1000) { lastHelloMs = now; sendHello(); }
  if (paired && now - lastBeatMs > HEARTBEAT_MS) { lastBeatMs = now; sendBeat(); }
  // 4. link notices
  if (paired && txFailStreak >= 5 && !linkLost) { linkLost = true; Serial.println("#LINK lost (partner not acknowledging)"); }
  if (linkLost && txOkSeen && txFailStreak == 0) { linkLost = false; Serial.println("#LINK ok"); }
  txOkSeen = false;
  if (lastRxMs && now - lastRssiMs > 2000 && now - lastRxMs < 5000) { lastRssiMs = now; Serial.printf("#RSSI %d\n", lastRssi); }
  // 5. screen
  oledLoop(now);
  delay(1);
}
