/*
 * ESP32 base controller for the Team RAW post-blast mine exploration rover.
 *
 *  - Skid-steer drive: one motor channel per side (wire the 2-3 motors of a side in parallel
 *    or use one driver per side). Supports DIR+PWM drivers (Cytron MDD10A / MD13S) or
 *    BTS7960 (RPWM/LPWM) - pick with MOTOR_DRIVER below.
 *  - Quadrature encoder on one wheel per side, PI speed loop at 50 Hz.
 *  - Sensors: MQ-4 (CH4), MQ-7 (CO), analog O2 cell (or set O2_I2C), PMS5003 dust (UART2),
 *    DHT22 temp/humidity, HMC5883L/QMC5883L heading (I2C).
 *  - Serial protocol to the Raspberry Pi: see rover_core/rover_core/protocol.py
 *
 *  SAFETY: MQ-series sensors are hobby-grade and need calibration (R0 in clean air). They are
 *  fine for a competition prototype, NOT for real mine-safety decisions. Real deployments need
 *  certified, intrinsically-safe gas detectors.
 *
 *  Board: ESP32 Dev Module. Libraries: "DHT sensor library" (Adafruit). Arduino-ESP32 core 2.x or 3.x.
 */
#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>

// ------------------------------------------------------------------ configuration
#define MOTOR_DRIVER_DIR_PWM 1
#define MOTOR_DRIVER_BTS7960 2
#define MOTOR_DRIVER MOTOR_DRIVER_DIR_PWM

// Left / right motor pins
#if MOTOR_DRIVER == MOTOR_DRIVER_DIR_PWM
const int L_PWM = 25, L_DIR = 26, R_PWM = 27, R_DIR = 14;
#else
const int L_RPWM = 25, L_LPWM = 26, R_RPWM = 27, R_LPWM = 14;
#endif
const bool L_INVERT = false, R_INVERT = true;     // flip if a side drives backwards

// Encoders (use input-capable pins; 34-39 have no pull-ups -> add 10k external)
const int L_ENC_A = 34, L_ENC_B = 35, R_ENC_A = 36, R_ENC_B = 39;
const bool L_ENC_INVERT = false, R_ENC_INVERT = true;

// Must match WHEEL_RADIUS_M and TICKS_PER_REV in .env on the Pi
const float WHEEL_RADIUS = 0.0625f;     // m
const long TICKS_PER_REV = 1320;        // per wheel revolution, x4 decoding, after gearbox
const float MAX_WHEEL_MPS = 0.6f;

// Speed PI gains (tune: start with KI = 0, raise KP until it tracks, then add KI)
float KP = 180.0f, KI = 900.0f, KFF = 380.0f;   // KFF: PWM per m/s feed-forward
const int PWM_MAX = 1023;                        // 10-bit
const int PWM_FREQ = 20000;

// Sensors
const int PIN_MQ4 = 32, PIN_MQ7 = 33, PIN_O2 = 4;   // ADC (use ADC1 pins only with WiFi on)
const int PIN_DHT = 13;
const int PMS_RX = 16, PMS_TX = 17;
const int PIN_BATT = 15;                         // battery divider (optional)
const float BATT_DIVIDER = 11.0f, BATT_LOW_V = 21.0f;  // 6S Li-ion example

// MQ calibration: Rs/R0 -> ppm  via  ppm = A * (Rs/R0)^B. Calibrate R0 in clean air!
const float MQ_RL = 10.0f;               // kOhm load resistor on module
float MQ4_R0 = 12.0f, MQ7_R0 = 18.0f;    // kOhm: measure Rs in clean air after 24 h burn-in, R0 = Rs / clean-air ratio
const float MQ4_A = 1012.7f, MQ4_B = -2.786f;    // CH4 curve (datasheet fit)
const float MQ7_A = 99.042f, MQ7_B = -1.518f;    // CO curve (datasheet fit)
const float O2_MV_AT_20_9 = 13.0f;       // analog O2 cell output in clean air (mV, after amp)

const uint32_t CMD_TIMEOUT_MS = 500;

// ------------------------------------------------------------------ state
volatile long encL = 0, encR = 0;
float tgtL = 0, tgtR = 0, velL = 0, velR = 0, intL = 0, intR = 0;
long lastEncL = 0, lastEncR = 0;
uint32_t lastCmdMs = 0, lastCtrl = 0, lastEncTx = 0, lastSens = 0, lastHb = 0, lastHead = 0;
bool estop = false, cmdTimeout = true, sensorFault = false, magOk = false;
uint8_t magAddr = 0;
DHT dht(PIN_DHT, DHT22);
HardwareSerial PMS(2);
float pm25 = NAN, pm10 = NAN;
String rx;

// ------------------------------------------------------------------ encoders (x4 quadrature)
void IRAM_ATTR isrL() {
  static uint8_t prev = 0;
  uint8_t s = (digitalRead(L_ENC_A) << 1) | digitalRead(L_ENC_B);
  static const int8_t T[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  encL += T[(prev << 2) | s]; prev = s;
}
void IRAM_ATTR isrR() {
  static uint8_t prev = 0;
  uint8_t s = (digitalRead(R_ENC_A) << 1) | digitalRead(R_ENC_B);
  static const int8_t T[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  encR += T[(prev << 2) | s]; prev = s;
}

// ------------------------------------------------------------------ PWM helpers (core 2.x / 3.x)
void pwmSetup(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, 10);
#else
  ledcSetup(ch, PWM_FREQ, 10); ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(int pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void driveSide(bool left, int pwm) {
  if ((left && L_INVERT) || (!left && R_INVERT)) pwm = -pwm;
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
#if MOTOR_DRIVER == MOTOR_DRIVER_DIR_PWM
  digitalWrite(left ? L_DIR : R_DIR, pwm >= 0 ? HIGH : LOW);
  pwmWrite(left ? L_PWM : R_PWM, left ? 0 : 1, abs(pwm));
#else
  int a = pwm > 0 ? pwm : 0, b = pwm < 0 ? -pwm : 0;
  pwmWrite(left ? L_RPWM : R_RPWM, left ? 0 : 2, a);
  pwmWrite(left ? L_LPWM : R_LPWM, left ? 1 : 3, b);
#endif
}

void stopMotors() { tgtL = tgtR = 0; intL = intR = 0; driveSide(true, 0); driveSide(false, 0); }

// ------------------------------------------------------------------ protocol
uint8_t xorsum(const String &s) { uint8_t c = 0; for (size_t i = 0; i < s.length(); i++) c ^= s[i]; return c; }
void sendFrame(const String &body) {
  char cs[4]; snprintf(cs, sizeof(cs), "%02X", xorsum(body));
  Serial.print(body); Serial.print('*'); Serial.print(cs); Serial.print('\n');
}

void handleLine(String line) {
  line.trim();
  int star = line.lastIndexOf('*');
  if (star < 0) return;
  String body = line.substring(0, star);
  if (strtoul(line.substring(star + 1).c_str(), nullptr, 16) != xorsum(body)) return;   // corrupt
  char kind = body.charAt(0);
  if (kind == 'M') {
    int c1 = body.indexOf(','), c2 = body.indexOf(',', c1 + 1);
    if (c1 < 0 || c2 < 0) return;
    float l = body.substring(c1 + 1, c2).toFloat(), r = body.substring(c2 + 1).toFloat();
    estop = false;
    tgtL = constrain(l, -MAX_WHEEL_MPS, MAX_WHEEL_MPS);
    tgtR = constrain(r, -MAX_WHEEL_MPS, MAX_WHEEL_MPS);
    lastCmdMs = millis(); cmdTimeout = false;
  } else if (kind == 'X') {
    estop = true; stopMotors();
  } else if (kind == 'P') {
    lastHb = 0;   // force heartbeat now
  }
}

// ------------------------------------------------------------------ sensors
float mqRatio(int pin, float r0) {
  float v = analogReadMilliVolts(pin) / 1000.0f;           // module output after 5V->3.3V divider
  v = v * 1.5f;                                            // undo 2:1(ish) divider: adjust to your wiring
  if (v < 0.05f) return NAN;
  float rs = MQ_RL * (5.0f - v) / v;
  return rs / r0;
}

void readPMS() {
  // PMS5003 frame: 0x42 0x4D len(2) data... ; PM2.5 atmospheric at bytes 12-13, PM10 at 14-15
  static uint8_t buf[32]; static int n = 0;
  while (PMS.available()) {
    uint8_t b = PMS.read();
    if (n == 0 && b != 0x42) continue;
    if (n == 1 && b != 0x4D) { n = 0; continue; }
    buf[n++] = b;
    if (n == 32) {
      uint16_t sum = 0; for (int i = 0; i < 30; i++) sum += buf[i];
      if (sum == ((buf[30] << 8) | buf[31])) {
        pm25 = (buf[12] << 8) | buf[13];
        pm10 = (buf[14] << 8) | buf[15];
      }
      n = 0;
    }
  }
}

void sendSensors() {
  float r4 = mqRatio(PIN_MQ4, MQ4_R0), r7 = mqRatio(PIN_MQ7, MQ7_R0);
  float ch4_ppm = isnan(r4) ? NAN : MQ4_A * pow(r4, MQ4_B);
  float co_ppm = isnan(r7) ? NAN : MQ7_A * pow(r7, MQ7_B);
  float o2 = analogReadMilliVolts(PIN_O2) * (20.9f / O2_MV_AT_20_9) / 1.0f;
  float t = dht.readTemperature(), h = dht.readHumidity();
  sensorFault = isnan(ch4_ppm) || isnan(co_ppm) || isnan(t);
  char b[160];
  snprintf(b, sizeof(b), "S,%lu,%.3f,%.1f,%.2f,%.0f,%.0f,%.1f,%.1f", (unsigned long)millis(),
           isnan(ch4_ppm) ? -1.0f : ch4_ppm / 10000.0f, isnan(co_ppm) ? -1.0f : co_ppm, o2,
           isnan(pm25) ? -1.0f : pm25, isnan(pm10) ? -1.0f : pm10,
           isnan(t) ? -99.0f : t, isnan(h) ? -1.0f : h);
  sendFrame(String(b));
}

bool magInit() {
  // HMC5883L at 0x1E, QMC5883L clone at 0x0D
  Wire.beginTransmission(0x1E);
  if (Wire.endTransmission() == 0) {
    magAddr = 0x1E;
    Wire.beginTransmission(0x1E); Wire.write(0x00); Wire.write(0x70); Wire.endTransmission();
    Wire.beginTransmission(0x1E); Wire.write(0x01); Wire.write(0x20); Wire.endTransmission();
    Wire.beginTransmission(0x1E); Wire.write(0x02); Wire.write(0x00); Wire.endTransmission();
    return true;
  }
  Wire.beginTransmission(0x0D);
  if (Wire.endTransmission() == 0) {
    magAddr = 0x0D;
    Wire.beginTransmission(0x0D); Wire.write(0x0B); Wire.write(0x01); Wire.endTransmission();
    Wire.beginTransmission(0x0D); Wire.write(0x09); Wire.write(0x1D); Wire.endTransmission();
    return true;
  }
  return false;
}

void sendHeading() {
  int16_t x, y, z;
  if (magAddr == 0x1E) {   // HMC: X, Z, Y big-endian from reg 0x03
    Wire.beginTransmission(0x1E); Wire.write(0x03); Wire.endTransmission();
    if (Wire.requestFrom(0x1E, 6) != 6) return;
    x = Wire.read() << 8 | Wire.read(); z = Wire.read() << 8 | Wire.read(); y = Wire.read() << 8 | Wire.read();
  } else {                 // QMC: X, Y, Z little-endian from reg 0x00
    Wire.beginTransmission(0x0D); Wire.write(0x00); Wire.endTransmission();
    if (Wire.requestFrom(0x0D, 6) != 6) return;
    x = Wire.read() | Wire.read() << 8; y = Wire.read() | Wire.read() << 8; z = Wire.read() | Wire.read() << 8;
  }
  (void)z;
  // NOTE: steel supports and motors distort the field underground; treat as a hint only.
  float hdg = atan2((float)y, (float)x) * 180.0f / PI;
  if (hdg < 0) hdg += 360.0f;
  char b[48]; snprintf(b, sizeof(b), "I,%lu,%.1f", (unsigned long)millis(), hdg);
  sendFrame(String(b));
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
  Serial.setRxBufferSize(512);
#if MOTOR_DRIVER == MOTOR_DRIVER_DIR_PWM
  pinMode(L_DIR, OUTPUT); pinMode(R_DIR, OUTPUT);
  pwmSetup(L_PWM, 0); pwmSetup(R_PWM, 1);
#else
  pwmSetup(L_RPWM, 0); pwmSetup(L_LPWM, 1); pwmSetup(R_RPWM, 2); pwmSetup(R_LPWM, 3);
#endif
  stopMotors();
  for (int p : {L_ENC_A, L_ENC_B, R_ENC_A, R_ENC_B}) pinMode(p, INPUT);
  attachInterrupt(L_ENC_A, isrL, CHANGE); attachInterrupt(L_ENC_B, isrL, CHANGE);
  attachInterrupt(R_ENC_A, isrR, CHANGE); attachInterrupt(R_ENC_B, isrR, CHANGE);
  analogReadResolution(12);
  dht.begin();
  PMS.begin(9600, SERIAL_8N1, PMS_RX, PMS_TX);
  Wire.begin();
  magOk = magInit();
}

void loop() {
  uint32_t now = millis();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handleLine(rx); rx = ""; }
    else if (rx.length() < 120) rx += c;
    else rx = "";
  }

  if (!cmdTimeout && now - lastCmdMs > CMD_TIMEOUT_MS) { cmdTimeout = true; stopMotors(); }

  if (now - lastCtrl >= 20) {             // 50 Hz speed loop
    float dt = (now - lastCtrl) / 1000.0f; lastCtrl = now;
    noInterrupts(); long l = encL, r = encR; interrupts();
    if (L_ENC_INVERT) l = -l;
    if (R_ENC_INVERT) r = -r;
    float mpt = 2 * PI * WHEEL_RADIUS / TICKS_PER_REV;
    velL = 0.7f * velL + 0.3f * (l - lastEncL) * mpt / dt;
    velR = 0.7f * velR + 0.3f * (r - lastEncR) * mpt / dt;
    lastEncL = l; lastEncR = r;
    if (estop || cmdTimeout) {
      driveSide(true, 0); driveSide(false, 0); intL = intR = 0;
    } else {
      float eL = tgtL - velL, eR = tgtR - velR;
      intL = constrain(intL + eL * dt, -0.5f, 0.5f);
      intR = constrain(intR + eR * dt, -0.5f, 0.5f);
      int pL = (tgtL == 0 && fabs(velL) < 0.02f) ? 0 : (int)(KFF * tgtL + KP * eL + KI * intL);
      int pR = (tgtR == 0 && fabs(velR) < 0.02f) ? 0 : (int)(KFF * tgtR + KP * eR + KI * intR);
      driveSide(true, pL); driveSide(false, pR);
    }
    if (now - lastEncTx >= 20) {
      lastEncTx = now;
      char b[64]; snprintf(b, sizeof(b), "E,%lu,%ld,%ld", (unsigned long)now, l, r);
      sendFrame(String(b));
    }
  }

  readPMS();
  if (now - lastSens >= 500) { lastSens = now; sendSensors(); }
  if (magOk && now - lastHead >= 200) { lastHead = now; sendHeading(); }
  if (now - lastHb >= 1000) {
    lastHb = now;
    float vb = analogReadMilliVolts(PIN_BATT) / 1000.0f * BATT_DIVIDER;
    int flags = (estop << 0) | (0 << 1) | (sensorFault << 2) | ((vb > 1.0f && vb < BATT_LOW_V) << 3) | (cmdTimeout << 4);
    char b[40]; snprintf(b, sizeof(b), "H,%lu,%d", (unsigned long)now, flags);
    sendFrame(String(b));
  }
}
