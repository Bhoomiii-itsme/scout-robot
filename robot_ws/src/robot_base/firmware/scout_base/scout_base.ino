/*
  esp32_firmware.ino  -  scout robot base firmware (Stage 1)
  ESP32 Arduino core 3.x, board: ESP32 Dev Module.

  Jetson <-> ESP32 over UART (Serial1, 115200 8N1, RX=GPIO13, TX=GPIO14), newline-terminated lines,
  checksum = XOR of every character before the '*', written as 2 uppercase hex digits:
     Jetson -> ESP32 :  v,<left_mps>,<right_mps>*XX
     ESP32 -> Jetson :  e,<micros>,<lr>,<rf>,<rr>*XX      (50 Hz, cumulative signed ticks, + = forward)
                        c,<flags>*XX                       (10 Hz, cliff sensors, see below; 5 Dec 2026)

  Control: per-side feed-forward + PI speed loop (same law as esp32_tuning.ino), 50 Hz.
  Left speed = LR encoder only (LF encoder is dead). Right speed = mean(RF, RR).
  The LF motor gets the same PWM as LR. Motors stop 500 ms after the last valid command.
  Stall guard: full PWM without motion for 1.5 s cuts the motors; they retry after 2 s (or when told to stop).
  USB serial (115200) prints a debug line at 5 Hz.

  CLIFF SENSORS (5 Dec 2026): two digital IR floor detectors at the front corners, pointing straight down
  (Sharp GP2Y0D810Z0F, 10 cm, or GP2Y0D805Z0F, 5 cm, on Pololu carriers), output LOW while they see the floor.
  Mount them so the floor is well inside their range (e.g. 3-6 cm below the 10 cm one).
    left  -> GPIO17, right -> GPIO19 (free pins, no boot strapping), VIN 5 V, GND.
  A pin that never reads "floor" in the first CLIFF_DETECT_MS after boot counts as NOT FITTED and is ignored,
  so the robot runs exactly as before until the sensors are wired. A fitted sensor that reads "no floor" for
  CLIFF_DEBOUNCE loop ticks (2 x 20 ms) blocks every FORWARD wheel target here, on the ESP32, whatever the
  Jetson sends; reversing is still allowed so Scout can back away. Cleared after the floor is seen again
  for CLIFF_CLEAR_MS. Reported as c,<flags>: bit0 left cliff, bit1 right cliff, bit2 left fitted,
  bit3 right fitted (the Jetson's base_controller publishes it; the safety monitor turns it into a STOP).
*/
#include <Arduino.h>

struct Side { float integ = 0, meas = 0; };   // must be above all functions (Arduino prototype generation)
struct Cliff { int pin; bool fitted = false; bool cliff = false; int bad = 0; uint32_t floorSince = 0; };  // same

// ================= FINAL TUNED VALUES =================
#define DIR_SIGN_L   -1
#define DIR_SIGN_R    1
#define ENC_SIGN_L    1
#define ENC_SIGN_R    1
#define MIN_PWM       65
#define FF_PWM_PER_MPS 724.0f     // rescaled 2026-10-19 for the corrected TICK_M (was 1400 with the old scale)
#define KP            155.0f      // rescaled (was 300)
#define KI            569.0f      // rescaled (was 1100)
#define V_MAX         0.27f        // m/s (TRUE speed after the scale fix; same motor limit as the old 0.14)
// Slowest speed the motors can actually hold. Targets below this are treated as 0: a smaller target
// would be forced up to MIN_PWM and run faster than commanded (PI cannot pull it back below MIN_PWM).
#define MIN_TARGET_MPS (MIN_PWM / FF_PWM_PER_MPS)   // = 0.0464 m/s
// ======================================================

// ---------------- pins ----------------
const int STBY = 4;
const int L_IN1 = 26, L_IN2 = 33;
const int R_IN1 = 21, R_IN2 = 23;
const int PWM_LF = 25, PWM_LR = 27, PWM_RF = 22, PWM_RR = 16;   // GPIO16: move if the module is a WROVER
const int LR_A = 32, LR_B = 18;
const int RF_A = 35, RF_B = 34;
const int RR_A = 36, RR_B = 39;
const int JETSON_RX = 13;          // ESP32 RX  <- Jetson pin 8
const int JETSON_TX = 14;          // ESP32 TX  -> Jetson pin 10

// ---------------- cliff sensors ----------------
#define CLIFF_ENABLE   1           // 0 = ignore the cliff pins completely
const int CLIFF_L = 17, CLIFF_R = 19;
const int CLIFF_FLOOR_LEVEL = LOW;               // pin level while the sensor sees the floor
const uint32_t CLIFF_DETECT_MS = 3000;           // a pin never at floor level in this time = not fitted
const int      CLIFF_DEBOUNCE  = 2;              // loop ticks (20 ms each) of "no floor" before blocking
const uint32_t CLIFF_CLEAR_MS  = 300;            // floor seen this long again before forward is allowed

// ---------------- constants ----------------
const int   PWM_FREQ = 20000;
const int   PWM_BITS = 8;
const float TICKS_PER_REV = 1163.0f;               // effective, from the 0.94 m tape test (odom read 0.486 m); was 2250
const float TICK_M   = PI * 0.083f / TICKS_PER_REV; // metres per tick
const uint32_t LOOP_US   = 20000;                  // 50 Hz
const uint32_t CMD_TIMEOUT_MS = 500;               // watchdog
const uint32_t STALL_MS  = 1500;                   // full PWM with no motion for this long -> cut motors
const uint32_t STALL_COOLDOWN_MS = 2000;           // after a cut, try again after this long (5 Dec 2026)

// ---------------- encoders ----------------
volatile long cLR = 0, cRF = 0, cRR = 0;
void IRAM_ATTR isrLR() { cLR += (digitalRead(LR_A) == digitalRead(LR_B)) ? 1 : -1; }
void IRAM_ATTR isrRF() { cRF += (digitalRead(RF_A) == digitalRead(RF_B)) ? 1 : -1; }
void IRAM_ATTR isrRR() { cRR += (digitalRead(RR_A) == digitalRead(RR_B)) ? 1 : -1; }

// ---------------- state ----------------
Side L, R;
float tgtL = 0, tgtR = 0;
uint32_t lastCmdMs = 0;
long prevLR = 0, prevRF = 0, prevRR = 0;
int pwmL = 0, pwmR = 0;
bool stalled = false;
uint32_t stallSince = 0;
uint32_t stalledAt = 0;
Cliff cliffL{CLIFF_L}, cliffR{CLIFF_R};
uint32_t bootMs = 0;

// ---------------- motors ----------------
void driveSide(bool left, int pwm) {
  pwm = constrain(pwm, -255, 255);
  int dir = left ? DIR_SIGN_L : DIR_SIGN_R;
  bool fwd = (pwm >= 0) == (dir > 0);
  digitalWrite(left ? L_IN1 : R_IN1, fwd ? HIGH : LOW);
  digitalWrite(left ? L_IN2 : R_IN2, fwd ? LOW : HIGH);
  int d = abs(pwm);
  if (left) { ledcWrite(PWM_LF, d); ledcWrite(PWM_LR, d); }
  else      { ledcWrite(PWM_RF, d); ledcWrite(PWM_RR, d); }
}
void stopAll() { driveSide(true, 0); driveSide(false, 0); }

// ---------------- control law (identical to esp32_tuning.ino) ----------------
int piOut(Side &s, float target, float dt) {
  if (fabsf(target) < MIN_TARGET_MPS) { s.integ = 0; return 0; }
  float err = target - s.meas;
  s.integ += err * dt;
  float iMax = 255.0f / max((float)KI, 1.0f);
  s.integ = constrain(s.integ, -iMax, iMax);
  float u = FF_PWM_PER_MPS * target + KP * err + KI * s.integ;
  float a = constrain(fabsf(u), (float)MIN_PWM, 255.0f);
  return (target >= 0 ? 1 : -1) * (int)a;
}

// ---------------- UART protocol ----------------
uint8_t xorCS(const char *s, size_t n) { uint8_t c = 0; for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i]; return c; }

char rxBuf[96]; size_t rxLen = 0;

void handleLine(char *line) {
  char *star = strchr(line, '*');
  if (!star) return;
  size_t n = star - line;
  uint8_t want = (uint8_t)strtol(star + 1, nullptr, 16);
  if (xorCS(line, n) != want) return;                 // bad checksum -> ignore
  *star = 0;
  float l, r;
  if (sscanf(line, "v,%f,%f", &l, &r) == 2) {
    tgtL = constrain(l, -V_MAX, V_MAX);
    tgtR = constrain(r, -V_MAX, V_MAX);
    lastCmdMs = millis();
  }
}

void pollUart() {
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\r') continue;
    if (c == '\n') { rxBuf[rxLen] = 0; if (rxLen) handleLine(rxBuf); rxLen = 0; }
    else if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = c;
    else rxLen = 0;                                   // overflow -> drop line
  }
}

void sendEncoders(long lr, long rf, long rr) {
  char buf[96];
  int n = snprintf(buf, sizeof(buf), "e,%lu,%ld,%ld,%ld", (unsigned long)micros(), lr, rf, rr);
  Serial1.printf("%s*%02X\n", buf, xorCS(buf, n));
}

// ---------------- cliff sensors ----------------
void updateCliff(Cliff &c, uint32_t now) {
  bool floorSeen = digitalRead(c.pin) == CLIFF_FLOOR_LEVEL;
  if (!c.fitted) {                                   // detection window: one floor reading = fitted
    if (floorSeen && now - bootMs <= CLIFF_DETECT_MS) c.fitted = true;
    return;
  }
  if (floorSeen) {
    c.bad = 0;
    if (!c.floorSince) c.floorSince = now;
    if (c.cliff && now - c.floorSince >= CLIFF_CLEAR_MS) c.cliff = false;
  } else {
    c.floorSince = 0;
    if (++c.bad >= CLIFF_DEBOUNCE) c.cliff = true;
  }
}

int cliffFlags() {
  return (cliffL.cliff ? 1 : 0) | (cliffR.cliff ? 2 : 0) | (cliffL.fitted ? 4 : 0) | (cliffR.fitted ? 8 : 0);
}

void sendCliff() {
  char buf[16];
  int n = snprintf(buf, sizeof(buf), "c,%d", cliffFlags());
  Serial1.printf("%s*%02X\n", buf, xorCS(buf, n));
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, JETSON_RX, JETSON_TX);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  ledcAttach(PWM_LF, PWM_FREQ, PWM_BITS); ledcAttach(PWM_LR, PWM_FREQ, PWM_BITS);
  ledcAttach(PWM_RF, PWM_FREQ, PWM_BITS); ledcAttach(PWM_RR, PWM_FREQ, PWM_BITS);
  stopAll();
  pinMode(LR_A, INPUT_PULLUP); pinMode(LR_B, INPUT_PULLUP);
  pinMode(RF_A, INPUT); pinMode(RF_B, INPUT);          // 34/35/36/39: input-only, no internal pull-ups
  pinMode(RR_A, INPUT); pinMode(RR_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(LR_A), isrLR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RF_A), isrRF, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_A), isrRR, CHANGE);
  pinMode(CLIFF_L, INPUT_PULLUP); pinMode(CLIFF_R, INPUT_PULLUP);   // unfitted pins read HIGH = "no floor"
  bootMs = millis();
  lastCmdMs = millis();
  Serial.println("scout base firmware ready (cliff sensors on GPIO17/19 if fitted)");
}

void loop() {
  static uint32_t next = micros();
  static uint32_t dbgMs = 0;

  pollUart();
  if ((int32_t)(micros() - next) < 0) return;
  next += LOOP_US;
  float dt = LOOP_US / 1e6f;

  // --- encoders (signs applied so that forward = positive) ---
  long a, b, c;
  noInterrupts(); a = cLR; b = cRF; c = cRR; interrupts();
  long lr = a * ENC_SIGN_L, rf = b * ENC_SIGN_R, rr = c * ENC_SIGN_R;
  float vl = (lr - prevLR) * TICK_M / dt;
  float vr = 0.5f * ((rf - prevRF) + (rr - prevRR)) * TICK_M / dt;
  prevLR = lr; prevRF = rf; prevRR = rr;
  L.meas = 0.5f * L.meas + 0.5f * vl;
  R.meas = 0.5f * R.meas + 0.5f * vr;

  // --- telemetry to Jetson ---
  sendEncoders(lr, rf, rr);

  // --- watchdog ---
  bool timedOut = (millis() - lastCmdMs) > CMD_TIMEOUT_MS;
  float tl = timedOut ? 0 : tgtL, tr = timedOut ? 0 : tgtR;

  // --- cliff sensors: no forward wheel motion while a fitted sensor sees no floor ---
#if CLIFF_ENABLE
  static uint8_t cliffTick = 0;
  uint32_t nowMs = millis();
  updateCliff(cliffL, nowMs);
  updateCliff(cliffR, nowMs);
  if (cliffL.cliff || cliffR.cliff) {
    if (tl > 0) tl = 0;
    if (tr > 0) tr = 0;
  }
  if (++cliffTick >= 5) { cliffTick = 0; sendCliff(); }      // 10 Hz
#endif

  // --- stall / runaway protection: full PWM but not moving ---
  bool pushing = (abs(pwmL) >= 250 && fabsf(L.meas) < 0.01f) || (abs(pwmR) >= 250 && fabsf(R.meas) < 0.01f);
  if (pushing) {
    if (!stallSince) stallSince = millis();
    if (!stalled && millis() - stallSince > STALL_MS) { stalled = true; stalledAt = millis(); }
  } else stallSince = 0;
  if (stalled) {
    // Re-arm when commanded to stop, or (5 Dec 2026) after STALL_COOLDOWN_MS: before, a Jetson that kept sending
    // the same small turn never re-armed it, and Scout sat still for minutes. A real jam cuts again after
    // STALL_MS, so the motors see at most 1.5 s of full PWM in every 3.5 s.
    if ((fabsf(tgtL) < MIN_TARGET_MPS && fabsf(tgtR) < MIN_TARGET_MPS) || millis() - stalledAt >= STALL_COOLDOWN_MS) {
      stalled = false; stallSince = 0;
      L.integ = R.integ = 0;                                   // start the retry from feed-forward, not full PWM
    } else {
      tl = tr = 0;
    }
  }

  // --- speed loop ---
  pwmL = piOut(L, tl, dt);
  pwmR = piOut(R, tr, dt);
  driveSide(true, pwmL);
  driveSide(false, pwmR);

  // --- USB debug (5 Hz) ---
  if (millis() - dbgMs >= 200) {
    dbgMs = millis();
    Serial.printf("tgt %.3f %.3f | meas %.3f %.3f | pwm %d %d | cliff %d%s%s\n", tl, tr, L.meas, R.meas, pwmL,
                  pwmR, cliffFlags(), timedOut ? " [timeout]" : "", stalled ? " [STALL]" : "");
  }
}
