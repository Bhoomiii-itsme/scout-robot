/*
  Scout ESP-NOW bridge: USB serial <-> ESP-NOW, one text line = one radio packet.

  Flash the SAME sketch on both ESP32 boards:
    * board 1 on the operator laptop's USB  (the website talks to it with Web Serial)
    * board 2 on a Jetson USB port          (the ROS node scout_web/radio_link talks to it)
  The robot's motor ESP32 (on the Jetson UART /dev/ttyTHS0) is a different board: do not flash it.

  Pairing is automatic: on first boot each board broadcasts a hello with PAIR_KEY; two boards with the
  same key pair with each other and remember it (flash). After that, data goes only to the paired board,
  encrypted if ENCRYPT is 1. Type "#UNPAIR" on the serial monitor to forget the partner.

  Serial (115200 baud), lines end with '\n':
    host -> board : any line          -> sent to the partner (max 248 bytes)
                    "#MAC"            -> prints this board's MAC and the partner's
                    "#UNPAIR"         -> forgets the partner and starts pairing again
                    "#STATUS"         -> prints pairing / link state
    board -> host : partner's lines as they arrive
                    "#..." lines are the board's own notices (#READY, #PAIRED, #RSSI -57, #LINK lost/ok, #ERR ...)
  The Scout software ignores any line without its own checksum, so the '#' notices never become commands.

  Built and tested to compile with Arduino-ESP32 core 3.3 (ESP-IDF 5.5); also compiles on cores 2.x/3.0-3.2.
*/
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <Preferences.h>

// ======================= settings: keep them IDENTICAL on both boards =======================
#define WIFI_CHANNEL   1                 // 1..13; both boards must use the same channel
#define PAIR_KEY       "scout-pair-1"    // change to your own word: boards pair only with the same key
#define ENCRYPT        1                 // 1 = encrypt data after pairing (CCMP)
#define LONG_RANGE     0                 // 1 = ESP-NOW Long Range mode (both boards!): further, slower
static const char PMK[17] = "Scout-PMK-change";   // exactly 16 characters, same on both boards
static const char LMK[17] = "Scout-LMK-change";   // exactly 16 characters, same on both boards
#define SERIAL_BAUD    115200
// =============================================================================================

#define MAX_LINE 248                     // 250-byte ESP-NOW limit minus the type byte (and spare)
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

static String macStr(const uint8_t *m) {
  char b[18];
  snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(b);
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
  Serial.printf("#PAIRED %s%s\n", macStr(peer).c_str(), ENCRYPT ? " (encrypted)" : "");
}

static void forget() {
  if (paired && esp_now_is_peer_exist(peer)) esp_now_del_peer(peer);
  paired = false;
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

static bool keyMatches(const uint8_t *d, int len) {
  size_t k = strlen(PAIR_KEY);
  return (size_t)len == k && memcmp(d, PAIR_KEY, k) == 0;
}

static void handlePacket(const RxPacket &p) {
  uint8_t myMac[6];
  WiFi.macAddress(myMac);
  char type = (char)p.data[0];
  if (type == 'H' && keyMatches(p.data + 1, p.len - 1)) {
    // a board with our key is looking for a partner: accept it if we are free or it IS our partner
    if (!paired || memcmp(p.mac, peer, 6) == 0) {
      if (!paired) setPartner(p.mac);
      sendAck(p.mac);
    }
  } else if (type == 'A' && p.len > 7 && memcmp(p.data + 1, myMac, 6) == 0 && keyMatches(p.data + 7, p.len - 7)) {
    if (!paired || memcmp(p.mac, peer, 6) != 0) setPartner(p.mac);
  } else if (type == 'D' && paired && memcmp(p.mac, peer, 6) == 0) {
    Serial.write(p.data + 1, p.len - 1);
    Serial.write('\n');
    lastRssi = p.rssi;
    lastRxMs = millis();
  }
  // anything else (other robots, other keys, unknown senders) is ignored
}

// ------------------------------------------------------------------ host commands
static void handleLine(const char *s, size_t n) {
  if (n == 0) return;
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
  uint8_t b[250];
  b[0] = 'D';
  memcpy(b + 1, s, n);
  esp_err_t e = esp_now_send(peer, b, n + 1);
  if (e != ESP_OK) Serial.printf("#ERR send failed (%d)\n", (int)e);
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setRxBufferSize(1024);
  rxQueue = xQueueCreate(16, sizeof(RxPacket));
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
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
  // 3. pairing hello while alone
  uint32_t now = millis();
  if (!paired && now - lastHelloMs > 1000) { lastHelloMs = now; sendHello(); }
  // 4. link notices
  if (paired && txFailStreak >= 5 && !linkLost) { linkLost = true; Serial.println("#LINK lost (partner not acknowledging)"); }
  if (linkLost && txOkSeen && txFailStreak == 0) { linkLost = false; Serial.println("#LINK ok"); }
  txOkSeen = false;
  if (lastRxMs && now - lastRssiMs > 2000 && now - lastRxMs < 5000) { lastRssiMs = now; Serial.printf("#RSSI %d\n", lastRssi); }
  delay(1);
}
