/*
 * pwm_bridge.cpp  --  ESP32 firmware for the 8-servo quadruped (plain PWM hobby servos, NO feedback)
 * ===================================================================================================
 *
 *   Jetson / laptop  <== USB serial 921600 ==>  ESP32  == 8 GPIO pins, 50 Hz servo pulses ==>  8 servos
 *     hardware_bridge / servo_tool              this file                                  (160 kg-cm)
 *
 * JOB OF THIS BOARD: a dumb, safe pulse generator. NO kinematics, NO calibration, NO gait.
 *   * Which GPIO drives which servo is NOT hard-coded: the Jetson sends the pin list in CONFIG
 *     (from config/hardware.yaml `gpio_pin`). Change wiring -> edit the yaml, no re-flash.
 *   * TARGETS = one pulse width (microseconds) per servo, clamped to [pulse_min, pulse_max].
 *   * OUTPUT on/off per servo. OFF = the pin stays LOW = no pulses = servo goes limp
 *     (most digital servos; a few hold their last position -- check yours with `servo_tool limp`).
 *   * After power-up / reset every pin is LOW (no pulses) until the Jetson has sent CONFIG,
 *     TARGETS and then OUTPUT on. So the servos never jump to some random default position.
 *   * Watchdog: if the Jetson goes silent for watchdog_ms -> hold the last pulses (default)
 *     or stop all pulses (watchdog_outputs_off: true in hardware.yaml).
 *   * STATE frame back to the Jetson state_hz times per second: what is being output + battery
 *     voltage (only if you wire a voltage divider to VSENSE_PIN). The servos themselves report NOTHING.
 *
 * Works with Arduino-ESP32 core 2.x and 3.x. Board: "ESP32 Dev Module". No extra libraries.
 */

#include <Arduino.h>

// ----------------------------------------------------------------- settings
#define FW_VERSION     1
#define PROTO_VERSION  2
#define HOST_BAUD      921600     // must match hardware.yaml `baud`
#define MAX_SERVOS     16
#define PWM_BITS       16         // 50 Hz, 16 bit -> 0.3 us per step

// Optional battery voltage: GPIO (ADC1 pin: 32..39) with a resistor divider, else -1.
// Example 3S LiPo: 100k from battery to the pin, 22k from the pin to GND -> ratio (100+22)/22.
#define VSENSE_PIN     -1
#define VSENSE_RATIO   (122.0f / 22.0f)

// ----------------------------------------------------------------- host protocol
// Frame: 0xAA 0x55 | type | len | payload[len] | crc8(type, len, payload)   (CRC-8, poly 0x07)
#define H_HELLO   0x01
#define H_CONFIG  0x02
#define H_TARGETS 0x03
#define H_OUTPUT  0x04
#define E_HELLO   0x81
#define E_CONFIG  0x82
#define E_OUTPUT  0x84
#define E_STATE   0x90
#define E_LOG     0x9F

// ----------------------------------------------------------------- state
uint8_t  nServos      = 0;
int8_t   pin[MAX_SERVOS];
uint16_t pulseUs[MAX_SERVOS];      // last target from the Jetson
bool     outOn[MAX_SERVOS];
bool     targetsValid = false;     // TARGETS received since the last CONFIG
uint16_t pwmHz        = 50;
uint8_t  stateHz      = 20;
uint16_t watchdogMs   = 500;
uint8_t  watchdogAct  = 0;         // 0 = hold last pulses, 1 = all outputs off
uint16_t pulseMin     = 500, pulseMax = 2500;
uint32_t lastHostMs   = 0;
bool     watchdogFired = false;
uint32_t lastStateMs  = 0;

// ================================================================= helpers
static uint8_t crc8(const uint8_t *d, int n, uint8_t crc = 0) {
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}
static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

static void sendHost(uint8_t type, const uint8_t *payload, uint8_t len) {
  uint8_t head[4] = {0xAA, 0x55, type, len};
  uint8_t crc = crc8(&head[2], 2);
  crc = crc8(payload, len, crc);
  Serial.write(head, 4);
  if (len) Serial.write(payload, len);
  Serial.write(crc);
}
static void logHost(const char *msg) { sendHost(E_LOG, (const uint8_t *)msg, (uint8_t)min((int)strlen(msg), 200)); }

// GPIOs that can drive a servo safely on a classic ESP32 (WROOM/WROVER)
static bool pinUsable(int p) {
  if (p < 0 || p > 33) return false;              // 34..39 are input-only
  if (p >= 6 && p <= 11) return false;            // connected to the flash chip
  if (p == 1 || p == 3) return false;             // USB serial TX/RX (the Jetson link!)
  return true;
}
static bool pinRisky(int p) {                     // strapping pins: glitch / pull at boot
  return p == 0 || p == 2 || p == 5 || p == 12 || p == 15;
}

// ================================================================= PWM (LEDC), core 2.x and 3.x
static uint32_t dutyFor(uint16_t us) {
  uint32_t period = 1000000UL / pwmHz;
  return (uint32_t)(((uint64_t)us * ((1UL << PWM_BITS) - 1)) / period);
}
static void pwmAttach(uint8_t i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin[i], pwmHz, PWM_BITS);
#else
  ledcSetup(i, pwmHz, PWM_BITS);
  ledcAttachPin(pin[i], i);
#endif
}
static void pwmDetach(uint8_t i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(pin[i]);
#else
  ledcDetachPin(pin[i]);
#endif
  pinMode(pin[i], OUTPUT);
  digitalWrite(pin[i], LOW);                      // no pulses = limp
}
static void pwmWrite(uint8_t i, uint16_t us) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin[i], dutyFor(us));
#else
  ledcWrite(i, dutyFor(us));
#endif
}

static void setOutput(uint8_t i, bool on) {
  if (on == outOn[i]) return;
  if (on) { pwmAttach(i); pwmWrite(i, pulseUs[i]); }
  else    { pwmDetach(i); }
  outOn[i] = on;
}
static void allOff() { for (uint8_t i = 0; i < nServos; i++) setOutput(i, false); }

// ================================================================= frame handlers
static void onConfig(const uint8_t *p, uint8_t len) {
  uint8_t reply[4] = {0, 0, 0, 0};
  uint8_t n = len ? p[0] : 0;
  if (n == 0 || n > MAX_SERVOS || len != 1 + n + 10) {
    logHost("CONFIG: bad length");
    sendHost(E_CONFIG, reply, 4);
    return;
  }
  allOff();                                       // never re-configure with pulses running
  uint16_t bad = 0;
  for (uint8_t i = 0; i < n; i++) {
    int pp = (int8_t)p[1 + i];
    if (!pinUsable(pp)) bad |= (1u << i);
    for (uint8_t j = 0; j < i; j++) if ((int8_t)p[1 + j] == pp) bad |= (1u << i);   // duplicate
  }
  const uint8_t *q = p + 1 + n;
  if (bad) {
    reply[1] = n; put16(&reply[2], bad);
    logHost("CONFIG refused: unusable or duplicate GPIO (see bad mask)");
    sendHost(E_CONFIG, reply, 4);
    return;
  }
  nServos = n;
  for (uint8_t i = 0; i < n; i++) {
    pin[i] = (int8_t)p[1 + i];
    outOn[i] = false;
    pulseUs[i] = 1500;
    pinMode(pin[i], OUTPUT);
    digitalWrite(pin[i], LOW);
    if (pinRisky(pin[i])) {
      char msg[80];
      snprintf(msg, sizeof msg, "WARNING: GPIO %d is a strapping pin (may twitch at boot)", pin[i]);
      logHost(msg);
    }
  }
  pwmHz = constrain(get16(q), 40, 330);
  stateHz = constrain(q[2], 1, 100);
  watchdogMs = get16(q + 3);
  watchdogAct = q[5];
  pulseMin = constrain(get16(q + 6), 400, 1500);
  pulseMax = constrain(get16(q + 8), 1500, 2600);
  targetsValid = false;
  watchdogFired = false;
  reply[0] = 1; reply[1] = n;
  sendHost(E_CONFIG, reply, 4);
}

static void onTargets(const uint8_t *p, uint8_t len) {
  uint8_t n = len ? p[0] : 0;
  if (n != nServos || len != 1 + 2 * n) return;
  for (uint8_t i = 0; i < n; i++) {
    uint16_t us = constrain(get16(p + 1 + 2 * i), pulseMin, pulseMax);
    pulseUs[i] = us;
    if (outOn[i]) pwmWrite(i, us);
  }
  targetsValid = true;
}

static void onOutput(const uint8_t *p, uint8_t len) {
  uint8_t reply[3] = {0, 0, 0};
  if (len == 3 && nServos) {
    uint16_t mask = get16(p);
    bool on = p[2];
    if (on && !targetsValid) {
      logHost("OUTPUT on refused: send TARGETS first (no pulse width known yet)");
    } else {
      for (uint8_t i = 0; i < nServos; i++) if (mask & (1u << i)) setOutput(i, on);
      reply[0] = 1;
      watchdogFired = false;
    }
  }
  uint16_t m = 0;
  for (uint8_t i = 0; i < nServos; i++) if (outOn[i]) m |= (1u << i);
  put16(&reply[1], m);
  sendHost(E_OUTPUT, reply, 3);
}

static void handleFrame(uint8_t type, const uint8_t *p, uint8_t len) {
  lastHostMs = millis();
  switch (type) {
    case H_HELLO: { uint8_t r[3] = {PROTO_VERSION, FW_VERSION, MAX_SERVOS}; sendHost(E_HELLO, r, 3); break; }
    case H_CONFIG:  onConfig(p, len); break;
    case H_TARGETS: onTargets(p, len); break;
    case H_OUTPUT:  onOutput(p, len); break;
    default: break;
  }
}

// ================================================================= serial parser
static uint8_t rx[260];
static int rxLen = 0;

static void serviceHost() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if (rxLen == 0 && b != 0xAA) continue;
    if (rxLen == 1 && b != 0x55) { rxLen = (b == 0xAA) ? 1 : 0; continue; }
    rx[rxLen++] = b;
    if (rxLen >= 4) {
      int need = 5 + rx[3];
      if (rxLen == need) {
        if (crc8(&rx[2], 2 + rx[3]) == rx[need - 1]) handleFrame(rx[2], &rx[4], rx[3]);
        rxLen = 0;
      }
    }
  }
}

// ================================================================= main
void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(HOST_BAUD);
#if VSENSE_PIN >= 0
  analogSetPinAttenuation(VSENSE_PIN, ADC_11db);
#endif
  delay(50);
  logHost("esp32_pwm_bridge ready, outputs OFF until configured");
}

void loop() {
  serviceHost();
  uint32_t now = millis();

  // watchdog
  bool anyOn = false;
  for (uint8_t i = 0; i < nServos; i++) anyOn |= outOn[i];
  if (anyOn && !watchdogFired && watchdogMs && now - lastHostMs > watchdogMs) {
    watchdogFired = true;
    if (watchdogAct == 1) { allOff(); logHost("WATCHDOG: host silent -> all outputs OFF (limp)"); }
    else                  { logHost("WATCHDOG: host silent -> holding last pulses"); }
  }

  // state report
  if (nServos && now - lastStateMs >= 1000UL / stateHz) {
    lastStateMs = now;
    uint8_t buf[10 + 2 * MAX_SERVOS];
    uint32_t t = now;
    memcpy(buf, &t, 4);                           // little-endian on ESP32
    buf[4] = nServos;
    uint16_t m = 0;
    for (uint8_t i = 0; i < nServos; i++) if (outOn[i]) m |= (1u << i);
    put16(&buf[5], m);
    buf[7] = (watchdogFired ? 1 : 0) | 2 | (targetsValid ? 4 : 0);
    uint16_t mv = 0;
#if VSENSE_PIN >= 0
    mv = (uint16_t)(analogReadMilliVolts(VSENSE_PIN) * VSENSE_RATIO);
#endif
    put16(&buf[8], mv);
    for (uint8_t i = 0; i < nServos; i++) put16(&buf[10 + 2 * i], pulseUs[i]);
    sendHost(E_STATE, buf, 10 + 2 * nServos);
  }
}
