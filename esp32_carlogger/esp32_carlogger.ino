// =====================================================================
//  CarLogger - ESP32 (ESP-WROOM-32) data logger for the GSM020 web app
//
//  - GPS  : u-blox M10 (Sologood M10-180) on UART2, set to 10 Hz UBX-NAV-PVT
//  - Body : ICM-42688-P on SPI   -> yaw rate, G-force, roll, pitch, heading, slip
//  - Wheel: BNO085 on SPI        -> steering-wheel angle (mounted on the column shaft)
//  - BLE  : one notify characteristic, 42-byte packet at 25 Hz (see README.md)
//
//  Libraries (Arduino Library Manager):
//    NimBLE-Arduino 2.x (h2zero)
//    SparkFun BNO08x Cortex Based IMU (SparkFun_BNO08x_Arduino_Library)
//  Board: "ESP32 Dev Module"
// =====================================================================
#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <math.h>

// ----------------------------- pins ----------------------------------
// SPI bus (VSPI): SCK 18, MISO 19, MOSI 23 - shared by both IMUs
static const int PIN_ICM_CS  = 5;
static const int PIN_BNO_CS  = 13;
static const int PIN_BNO_INT = 14;
static const int PIN_BNO_RST = 27;
static const int PIN_GPS_RX  = 16;   // ESP32 RX  <- GPS "T"
static const int PIN_GPS_TX  = 17;   // ESP32 TX  -> GPS "R"
// reserved for later: I2C 21/22 (ADS1115), CAN 25/26 (SN65HVD230)

// ----------------------------- settings ------------------------------
static const char *BLE_NAME = "CarLogger";
#define SVC_UUID  "c0de0001-7c3a-4c2e-9a51-3f2b8e6d1a00"
#define DATA_UUID "c0de0002-7c3a-4c2e-9a51-3f2b8e6d1a00"   // notify: 42-byte packet
#define CMD_UUID  "c0de0003-7c3a-4c2e-9a51-3f2b8e6d1a00"   // write : 1-byte command

// How the ICM-42688-P board is mounted. Vehicle frame: X forward, Y left, Z up.
// Each entry says which sensor axis (1=X, 2=Y, 3=Z, negative = reversed) points
// along vehicle X, Y and Z. Default: chip lying flat, its X arrow pointing forward.
static const int BODY_AXES[3] = {1, 2, 3};

static const uint32_t PACKET_MS   = 40;     // 25 Hz
static const uint32_t BODY_US     = 2500;   // 400 Hz body IMU
static const int      RING_N      = 1500;   // 60 s of packets kept while BLE is down

// commands written to CMD_UUID
enum : uint8_t { CMD_STEER_ZERO = 0x01, CMD_STEER_LEARN = 0x02, CMD_BODY_LEVEL = 0x03, CMD_FORGET = 0x7F };
// GPS update rate: write 0x20 + Hz (1..20), e.g. 0x2A = 10 Hz. Saved in flash.
static const uint8_t CMD_GPS_RATE = 0x20, GPS_HZ_MAX = 20;
static uint8_t gpsHz = 10;

// ----------------------------- packet --------------------------------
#pragma pack(push, 1)
struct Packet {
  uint8_t  header;     // 0xAA
  uint8_t  version;    // 1
  uint16_t seq;
  uint32_t time_ms;
  int16_t  steer;      // steering wheel x0.1 deg, RIGHT positive
  int16_t  yaw_rate;   // x0.01 deg/s, LEFT (counter-clockwise) positive
  int16_t  ax, ay, az; // x0.001 g, gravity removed. ax forward +, ay left +, az up +
  int16_t  roll;       // x0.01 deg, right side down +
  int16_t  pitch;      // x0.01 deg, nose up +
  uint16_t heading;    // x0.01 deg, clockwise from north (IMU, corrected by GPS)
  int32_t  lat, lon;   // x1e-7 deg
  uint16_t speed;      // x0.01 km/h
  uint16_t course;     // x0.01 deg, GPS direction of travel
  uint8_t  sats;
  uint8_t  flags;
  int16_t  slip;       // x0.01 deg, heading - course (nose left of travel +)
  uint16_t crc;        // CRC-16/CCITT-FALSE of bytes 0..39
};
#pragma pack(pop)
static_assert(sizeof(Packet) == 42, "packet must be 42 bytes");

enum : uint8_t {
  F_GPS_NEW = 1, F_GPS_FIX = 2, F_STEER_CAL = 4, F_BODY_OK = 8,
  F_STEER_OK = 16, F_REPLAY = 32, F_LEARNING = 64, F_BODY_LEVEL = 128
};

// ----------------------------- small vector math ---------------------
struct V3 { float x, y, z; };
static inline V3 v3(float x, float y, float z) { return {x, y, z}; }
static inline V3 add(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V3 sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V3 mul(V3 a, float k) { return {a.x * k, a.y * k, a.z * k}; }
static inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static inline float norm(V3 a) { return sqrtf(dot(a, a)); }
static inline V3 unit(V3 a) { float n = norm(a); return n > 1e-6f ? mul(a, 1.0f / n) : v3(0, 0, 0); }
static inline float wrap180(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }
static inline float wrap360(float a) { while (a >= 360) a -= 360; while (a < 0) a += 360; return a; }
static const float RAD = 57.2957795f;

// rotation matrix that turns vector g into +Z (used for "level" calibration)
static void levelMatrix(V3 g, float R[3][3]) {
  g = unit(g);
  V3 z = v3(0, 0, 1), k = cross(g, z);
  float s = norm(k), c = dot(g, z);
  if (s < 1e-6f) {                       // already level (or upside down)
    float sign = c > 0 ? 1.f : -1.f;
    float I[3][3] = {{1, 0, 0}, {0, sign, 0}, {0, 0, sign}};
    memcpy(R, I, sizeof(I));
    return;
  }
  k = mul(k, 1.0f / s);
  float K[3][3] = {{0, -k.z, k.y}, {k.z, 0, -k.x}, {-k.y, k.x, 0}};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      float kk = 0;
      for (int m = 0; m < 3; m++) kk += K[i][m] * K[m][j];
      R[i][j] = (i == j ? 1.f : 0.f) + s * K[i][j] + (1 - c) * kk;
    }
}
static V3 matmul(const float R[3][3], V3 v) {
  return {R[0][0] * v.x + R[0][1] * v.y + R[0][2] * v.z,
          R[1][0] * v.x + R[1][1] * v.y + R[1][2] * v.z,
          R[2][0] * v.x + R[2][1] * v.y + R[2][2] * v.z};
}
static V3 mountMap(V3 s) {                // sensor axes -> vehicle axes (BODY_AXES)
  float a[3] = {s.x, s.y, s.z}, o[3];
  for (int i = 0; i < 3; i++) { int k = BODY_AXES[i]; o[i] = (k > 0 ? 1 : -1) * a[abs(k) - 1]; }
  return {o[0], o[1], o[2]};
}

// ----------------------------- state ---------------------------------
Preferences prefs;
SPISettings icmSpi(8000000, MSBFIRST, SPI_MODE0);
BNO08x bno;

// GPS
struct Gps { int32_t lat = 0, lon = 0; float speedKmh = 0, course = 0; uint8_t sats = 0; bool fix = false; uint32_t at = 0; } gps;
volatile bool gpsNew = false;

// body IMU
bool icmPresent = false, bodyOk = false, bodyLeveled = false;
float levelR[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
V3 gyroBias = {0, 0, 0};
float roll = 0, pitch = 0, headingCw = 0, yawUp = 0;   // deg, deg, deg, deg/s (left +)
V3 linAcc = {0, 0, 0};                                  // g, vehicle frame
bool headingInit = false;
uint32_t bodyLastUs = 0, stillSinceMs = 0;
V3 levelSum = {0, 0, 0}; int levelN = -1;               // >=0 while leveling
V3 biasSum = {0, 0, 0}; int biasN = 0; bool biasDone = false;

// steering IMU
bool steerOk = false;
uint32_t steerLastMs = 0, steerGyroUs = 0;
V3 steerAxis = {1, 0, 0}; bool axisOk = false;           // column axis in BNO frame, right turn = +
V3 steerUp = {0, 0, 1}; bool upOk = false;               // gravity "up" in BNO frame
V3 g0 = {0, 0, 1}; bool g0Ok = false;                    // "up" when the wheel was straight
float steerDeg = 0; bool steerInit = false;
bool learning = false; V3 learnSum = {0, 0, 0}; float learnTurned = 0; bool learnSignSet = false;
uint32_t straightSinceMs = 0;

// BLE
NimBLECharacteristic *dataCh = nullptr;
volatile bool bleConnected = false;
volatile int pendingCmd = -1;
Packet ring[RING_N];
int ringHead = 0, ringCount = 0;    // ringHead = next slot to write
uint16_t seq = 0;

// ----------------------------- CRC -----------------------------------
static uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) { c ^= (uint16_t)(*d++) << 8; for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1; }
  return c;
}

// ----------------------------- storage -------------------------------
static void saveCal() {
  prefs.putBool("lvl", bodyLeveled);
  prefs.putBytes("R", levelR, sizeof(levelR));
  prefs.putBool("axOk", axisOk);
  prefs.putBytes("ax", &steerAxis, sizeof(steerAxis));
  prefs.putBool("g0Ok", g0Ok);
  prefs.putBytes("g0", &g0, sizeof(g0));
}
static void loadCal() {
  gpsHz = prefs.getUChar("gpsHz", 10);
  if (gpsHz < 1 || gpsHz > GPS_HZ_MAX) gpsHz = 10;
  bodyLeveled = prefs.getBool("lvl", false);
  if (bodyLeveled) prefs.getBytes("R", levelR, sizeof(levelR));
  axisOk = prefs.getBool("axOk", false);
  if (axisOk) prefs.getBytes("ax", &steerAxis, sizeof(steerAxis));
  g0Ok = prefs.getBool("g0Ok", false);
  if (g0Ok) prefs.getBytes("g0", &g0, sizeof(g0));
}

// ======================================================================
//  GPS: u-blox M10, UBX protocol
// ======================================================================
static void ubxSend(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len) {
  uint8_t hdr[6] = {0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6; i++) { a += hdr[i]; b += a; }
  for (int i = 0; i < len; i++) { a += pl[i]; b += a; }
  Serial2.write(hdr, 6); Serial2.write(pl, len); Serial2.write(a); Serial2.write(b);
}
// UBX-CFG-VALSET (RAM + BBR) with a list of key/value pairs
static void valset(const uint32_t *keys, const uint32_t *vals, const uint8_t *sizes, int n) {
  uint8_t pl[64]; int p = 0;
  pl[p++] = 0; pl[p++] = 0x03; pl[p++] = 0; pl[p++] = 0;
  for (int i = 0; i < n; i++) {
    for (int k = 0; k < 4; k++) pl[p++] = (keys[i] >> (8 * k)) & 0xFF;
    for (int k = 0; k < sizes[i]; k++) pl[p++] = (vals[i] >> (8 * k)) & 0xFF;
  }
  ubxSend(0x06, 0x8A, pl, p);
}
static volatile int gpsAck = -1;   // -1 no answer, 1 ACK, 0 NAK (for CFG-VALSET)
static void gpsPoll();
static void gpsWaitAck(const char *what) {
  gpsAck = -1; uint32_t t0 = millis();
  while (gpsAck < 0 && millis() - t0 < 500) { gpsPoll(); delay(1); }
  Serial.printf("GPS config %-12s: %s\n", what, gpsAck == 1 ? "ACK (accepted)" : gpsAck == 0 ? "NAK (REJECTED)" : "no answer");
}
// update rate + satellite systems. Above 10 Hz the M10 needs fewer systems:
// GPS + Galileo only (GLONASS and BeiDou off). Changing systems restarts the GPS briefly.
static void gpsApplyRate() {
  bool fast = gpsHz > 10;
  { const uint32_t k[] = {0x1031001F, 0x10310021, 0x10310022, 0x10310025};   // GPS, GAL, BDS, GLO enable
    const uint32_t v[] = {1, 1, fast ? 0u : 1u, fast ? 0u : 1u};
    const uint8_t  s[] = {1, 1, 1, 1};
    valset(k, v, s, 4); gpsWaitAck(fast ? "gnss GPS+GAL" : "gnss all"); }
  { const uint32_t k[] = {0x30210001}; const uint32_t v[] = {1000u / gpsHz}; const uint8_t s[] = {2};
    valset(k, v, s, 1); gpsWaitAck("rate"); }
  Serial.printf("GPS rate set to %u Hz\n", gpsHz);
}
static void gpsConfigure() {
  // 1) switch the module's UART to 115200, whatever baud it is on now
  const uint32_t bauds[] = {38400, 9600, 115200, 57600, 230400};
  const uint32_t kBaud[] = {0x40520001}; const uint32_t vBaud[] = {115200}; const uint8_t sBaud[] = {4};
  for (uint32_t b : bauds) { Serial2.updateBaudRate(b); delay(30); valset(kBaud, vBaud, sBaud, 1); Serial2.flush(); delay(60); }
  Serial2.updateBaudRate(115200); delay(100);
  // 2) each group sent on its own, so one rejected key cannot cancel the others;
  //    the GPS answer (ACK = accepted, NAK = rejected) is printed for each
  { // UBX-NAV-PVT on, NMEA off
    const uint32_t k[] = {0x20910007, 0x10740002, 0x10740001};
    const uint32_t v[] = {1, 0, 1};
    const uint8_t  s[] = {1, 1, 1};
    valset(k, v, s, 3); gpsWaitAck("output");
  }
  gpsApplyRate();
  { // dynamic model = automotive (4)
    const uint32_t k[] = {0x20110021}; const uint32_t v[] = {4}; const uint8_t s[] = {1};
    valset(k, v, s, 1); gpsWaitAck("automotive");
  }
  { // static hold: below 0.5 m/s position is held (speed 0) until moved > 10 m
    const uint32_t k[] = {0x20250038, 0x3025003B}; const uint32_t v[] = {50, 10}; const uint8_t s[] = {1, 2};
    valset(k, v, s, 2); gpsWaitAck("static hold");
  }
}
static int32_t rdI4(const uint8_t *p) { return (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24); }
static void onNavPvt(const uint8_t *p, uint16_t len) {
  if (len < 92) return;
  uint8_t fixType = p[20], flags = p[21];
  gps.fix = (flags & 1) && fixType >= 2 && fixType <= 4;
  gps.sats = p[23];
  gps.lon = rdI4(p + 24);
  gps.lat = rdI4(p + 28);
  gps.speedKmh = rdI4(p + 60) * 0.0036f;            // mm/s -> km/h
  gps.course = rdI4(p + 64) * 1e-5f;                // deg
  gps.at = millis();
  gpsNew = true;
}
static void gpsPoll() {
  static uint8_t st = 0, cls, id, ca, cb; static uint16_t len, idx; static uint8_t buf[100];
  while (Serial2.available()) {
    uint8_t c = Serial2.read();
    switch (st) {
      case 0: st = c == 0xB5 ? 1 : 0; break;
      case 1: st = c == 0x62 ? 2 : (c == 0xB5 ? 1 : 0); break;
      case 2: cls = c; ca = c; cb = ca; st = 3; break;
      case 3: id = c; ca += c; cb += ca; st = 4; break;
      case 4: len = c; ca += c; cb += ca; st = 5; break;
      case 5: len |= c << 8; ca += c; cb += ca; idx = 0; st = len > sizeof(buf) ? 0 : (len ? 6 : 7); break;
      case 6: buf[idx++] = c; ca += c; cb += ca; if (idx >= len) st = 7; break;
      case 7: st = c == ca ? 8 : 0; break;
      case 8:
        if (c == cb && cls == 0x01 && id == 0x07) onNavPvt(buf, len);
        if (c == cb && cls == 0x05 && len >= 2 && buf[0] == 0x06 && buf[1] == 0x8A) gpsAck = id == 0x01 ? 1 : 0;
        st = 0; break;
    }
  }
}

// ======================================================================
//  Body IMU: ICM-42688-P
// ======================================================================
static void icmWrite(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(icmSpi); digitalWrite(PIN_ICM_CS, LOW);
  SPI.transfer(reg & 0x7F); SPI.transfer(val);
  digitalWrite(PIN_ICM_CS, HIGH); SPI.endTransaction();
}
static void icmRead(uint8_t reg, uint8_t *out, int n) {
  SPI.beginTransaction(icmSpi); digitalWrite(PIN_ICM_CS, LOW);
  SPI.transfer(reg | 0x80);
  for (int i = 0; i < n; i++) out[i] = SPI.transfer(0);
  digitalWrite(PIN_ICM_CS, HIGH); SPI.endTransaction();
}
static bool icmBegin() {
  icmWrite(0x76, 0x00);                 // register bank 0
  icmWrite(0x11, 0x01); delay(5);       // soft reset
  uint8_t who = 0; icmRead(0x75, &who, 1);
  if (who != 0x47) { Serial.printf("ICM-42688-P not found (WHO_AM_I=0x%02X)\n", who); return false; }
  icmWrite(0x4F, (0b010 << 5) | 0x06); // gyro  +-500 dps, 1 kHz
  icmWrite(0x50, (0b001 << 5) | 0x06); // accel +-8 g,    1 kHz
  icmWrite(0x4E, 0x0F);                 // gyro + accel low-noise mode
  delay(50);
  return true;
}
static void bodyUpdate(float dt) {
  uint8_t b[14]; icmRead(0x1D, b, 14);
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  V3 a = mountMap(v3(s16(2) / 4096.f, s16(4) / 4096.f, s16(6) / 4096.f));      // g
  V3 w = mountMap(v3(s16(8) / 65.5f, s16(10) / 65.5f, s16(12) / 65.5f));        // deg/s
  uint32_t now = millis();

  // level calibration: average gravity while the car stands still
  if (levelN >= 0) {
    levelSum = add(levelSum, a);
    if (++levelN >= 800) { levelMatrix(levelSum, levelR); bodyLeveled = true; levelN = -1; saveCal(); Serial.println("body leveled"); }
  }
  a = matmul(levelR, a); w = matmul(levelR, w);

  // gyro bias: 2 s average at start-up, then slow updates whenever the car stands still
  if (!biasDone) {
    biasSum = add(biasSum, w);
    if (++biasN >= 800) { gyroBias = mul(biasSum, 1.0f / biasN); biasDone = true; }
    return;
  }
  bool gpsStill = gps.fix ? gps.speedKmh < 0.8f : true;
  V3 wr = sub(w, gyroBias);
  if (gpsStill && norm(wr) < 1.5f && fabsf(norm(a) - 1) < 0.03f) {
    if (!stillSinceMs) stillSinceMs = now;
    if (now - stillSinceMs > 2000) gyroBias = add(gyroBias, mul(wr, 0.002f));
  } else stillSinceMs = 0;
  w = wr;

  // roll / pitch: gyro, slowly pulled to the accelerometer when the car is not accelerating
  roll  += w.x * dt;
  pitch += -w.y * dt;
  float an = norm(a);
  if (fabsf(an - 1) < 0.05f && fabsf(yawUp) < 5) {
    float rA = atan2f(a.y, a.z) * RAD, pA = atan2f(a.x, sqrtf(a.y * a.y + a.z * a.z)) * RAD;
    roll  += (rA - roll) * 0.4f * dt;
    pitch += (pA - pitch) * 0.4f * dt;
  }
  float cr = cosf(roll / RAD), sr = sinf(roll / RAD), cp = cosf(pitch / RAD), sp = sinf(pitch / RAD);
  yawUp = (w.y * sr + w.z * cr) / fmaxf(0.2f, cp);              // deg/s about vertical, left +
  V3 gB = v3(sp, sr * cp, cr * cp);                              // gravity (as felt) in vehicle frame
  linAcc = sub(a, gB);

  // heading: integrate yaw, gently pulled to the GPS course when moving
  headingCw = wrap360(headingCw - yawUp * dt);
  bodyOk = true;
}
static void headingGpsFix() {
  if (!gps.fix || gps.speedKmh < 15) return;
  if (!headingInit) { headingCw = gps.course; headingInit = true; return; }
  headingCw = wrap360(headingCw + wrap180(gps.course - headingCw) * 0.03f);
}

// ======================================================================
//  Steering IMU: BNO085 on the column shaft
// ======================================================================
static bool bnoBegin() {
  if (!bno.beginSPI(PIN_BNO_CS, PIN_BNO_INT, PIN_BNO_RST, 1000000, SPI)) { Serial.println("BNO085 not found"); return false; }
  bno.enableGyro(5);       // calibrated gyroscope, 200 Hz
  bno.enableGravity(10);   // gravity vector, 100 Hz
  return true;
}
static float gravityAngle() {    // absolute wheel angle from gravity, -180..180, right +
  V3 a = steerAxis;
  V3 p0 = sub(g0, mul(a, dot(g0, a))), p = sub(steerUp, mul(a, dot(steerUp, a)));
  if (norm(p0) < 0.2f || norm(p) < 0.2f) return NAN;            // column too close to vertical
  float rot = atan2f(dot(cross(p0, p), a), dot(p0, p)) * RAD;   // how "up" moved in the sensor frame
  return -rot;                                                   // the wheel turned the other way
}
static void steerGyro(V3 ws, float dt) {
  // ws: deg/s in BNO frame
  float wn = norm(ws);
  bool carStill = fabsf(yawUp) < 2 && (!gps.fix || gps.speedKmh < 1);
  if (learning && carStill && wn > 40) {
    V3 v = mul(ws, 1.0f / wn);
    if (!learnSignSet) { learnSum = mul(v, 1e-3f); learnSignSet = true; }  // first turn = RIGHT
    if (dot(v, learnSum) < 0) v = mul(v, -1);
    learnSum = add(learnSum, mul(v, wn * dt));
    learnTurned += wn * dt;
    if (learnTurned > 400) {
      steerAxis = unit(learnSum); axisOk = true; learning = false; saveCal();
      Serial.printf("steering axis learned %.2f %.2f %.2f\n", steerAxis.x, steerAxis.y, steerAxis.z);
    }
  }
  V3 a = axisOk ? steerAxis : (learnSignSet ? unit(learnSum) : steerAxis);
  float carOnAxis = upOk ? yawUp * dot(a, steerUp) : 0;         // car yaw seen by the wheel sensor
  float rate = dot(ws, a) - carOnAxis;                            // deg/s, right +
  steerDeg += rate * dt;

  if (!axisOk || !g0Ok || !upOk) return;
  float ga = gravityAngle();
  if (isnan(ga)) return;
  if (!steerInit) { steerDeg = ga; steerInit = true; return; }   // absolute angle at power-up
  // gravity correction while the car is steady (no cornering / braking)
  bool steady = fabsf(yawUp) < 3 && fabsf(linAcc.x) < 0.08f && fabsf(linAcc.y) < 0.08f && fabsf(rate) < 20;
  if (steady) steerDeg += wrap180(ga - wrap180(steerDeg)) * fminf(1, 0.5f * dt);
  // straight driving at speed: ease back to the nearest full turn
  uint32_t now = millis();
  if (gps.fix && gps.speedKmh > 40 && fabsf(yawUp) < 1) {
    if (!straightSinceMs) straightSinceMs = now;
    if (now - straightSinceMs > 3000) {
      float k = roundf(steerDeg / 360) * 360, e = steerDeg - k;
      if (fabsf(e) < 25) steerDeg -= e * fminf(1, 0.5f * dt);
    }
  } else straightSinceMs = 0;
}
static bool bnoPresent = false;
static void steerPoll() {
  if (!bnoPresent) return;          // no BNO085: polling it would stall the loop
  if (bno.wasReset()) { bno.enableGyro(5); bno.enableGravity(10); }
  for (int i = 0; i < 8 && bno.getSensorEvent(); i++) {
    uint8_t id = bno.getSensorEventID();
    if (id == SENSOR_REPORTID_GYROSCOPE_CALIBRATED) {
      uint32_t now = micros();
      float dt = steerGyroUs ? (now - steerGyroUs) * 1e-6f : 0;
      steerGyroUs = now;
      if (dt > 0.05f) dt = 0.005f;
      steerGyro(v3(bno.getGyroX() * RAD, bno.getGyroY() * RAD, bno.getGyroZ() * RAD), dt);
      steerLastMs = millis(); steerOk = true;
    } else if (id == SENSOR_REPORTID_GRAVITY) {
      // BNO08x follows the Android convention: at rest the vector points UP (+9.81 on Z when flat)
      steerUp = unit(v3(bno.getGravityX(), bno.getGravityY(), bno.getGravityZ()));
      upOk = true;
    }
  }
  if (millis() - steerLastMs > 200) steerOk = false;
}

// ======================================================================
//  BLE
// ======================================================================
class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *s, NimBLEConnInfo &info) override {
    bleConnected = true;
    s->updateConnParams(info.getConnHandle(), 12, 24, 0, 400);   // 15-30 ms interval
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override {
    bleConnected = false;
    NimBLEDevice::startAdvertising();
  }
};
class CmdCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    std::string v = c->getValue();
    if (!v.empty()) pendingCmd = (uint8_t)v[0];
  }
};
static void bleBegin() {
  NimBLEDevice::init(BLE_NAME);
  NimBLEDevice::setMTU(247);
  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->setCallbacks(new ServerCb());
  NimBLEService *svc = srv->createService(SVC_UUID);
  dataCh = svc->createCharacteristic(DATA_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *cmd = svc->createCharacteristic(CMD_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  cmd->setCallbacks(new CmdCb());
  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setName(BLE_NAME);          // name only: a 128-bit UUID + name do not fit in one advert
  adv->start();
}
static void handleCmd(int c) {
  if (c > CMD_GPS_RATE && c <= CMD_GPS_RATE + GPS_HZ_MAX) {
    gpsHz = c - CMD_GPS_RATE; prefs.putUChar("gpsHz", gpsHz); gpsApplyRate(); return;
  }
  switch (c) {
    case CMD_STEER_ZERO:                // wheel straight now
      if (upOk) { g0 = steerUp; g0Ok = true; }
      steerDeg = 0; steerInit = true; saveCal();
      Serial.println("steering zeroed"); break;
    case CMD_STEER_LEARN:               // turn RIGHT first, then left/right lock to lock
      learning = true; learnSum = v3(0, 0, 0); learnTurned = 0; learnSignSet = false;
      Serial.println("learning steering axis"); break;
    case CMD_BODY_LEVEL:                // car parked on level ground
      levelSum = v3(0, 0, 0); levelN = 0;
      { float I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; memcpy(levelR, I, sizeof(I)); }
      roll = pitch = 0;
      Serial.println("leveling body IMU"); break;
    case CMD_FORGET:
      prefs.clear(); bodyLeveled = axisOk = g0Ok = false; steerInit = false;
      { float I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; memcpy(levelR, I, sizeof(I)); }
      Serial.println("calibration cleared"); break;
  }
}

// ----------------------------- packets -------------------------------
static int16_t clamp16(float v) { return (int16_t)fmaxf(-32768, fminf(32767, roundf(v))); }
static void buildPacket(Packet &p) {
  p.header = 0xAA; p.version = 1; p.seq = seq++; p.time_ms = millis();
  p.steer    = clamp16(steerDeg * 10);
  p.yaw_rate = clamp16(yawUp * 100);
  p.ax = clamp16(linAcc.x * 1000); p.ay = clamp16(linAcc.y * 1000); p.az = clamp16(linAcc.z * 1000);
  p.roll = clamp16(roll * 100); p.pitch = clamp16(pitch * 100);
  p.heading = (uint16_t)(wrap360(headingCw) * 100);
  p.lat = gps.lat; p.lon = gps.lon;
  p.speed  = (uint16_t)fminf(65535, gps.speedKmh * 100);
  p.course = (uint16_t)(wrap360(gps.course) * 100);
  p.sats = gps.sats;
  bool slipOk = gps.fix && gps.speedKmh > 15 && headingInit;
  p.slip = slipOk ? clamp16(wrap180(headingCw - gps.course) * 100) : 0;
  uint8_t f = 0;
  if (gpsNew) { f |= F_GPS_NEW; gpsNew = false; }
  if (gps.fix && millis() - gps.at < 1000) f |= F_GPS_FIX;
  if (axisOk && g0Ok && steerInit) f |= F_STEER_CAL;
  if (bodyOk && biasDone) f |= F_BODY_OK;
  if (steerOk) f |= F_STEER_OK;
  if (learning) f |= F_LEARNING;
  if (bodyLeveled) f |= F_BODY_LEVEL;
  p.flags = f;
  p.crc = crc16((const uint8_t *)&p, 40);
}
// every packet goes into the ring; the sender drains it in order, so after a
// BLE drop the missed packets are sent first (flagged F_REPLAY), then live ones
static void ringPush(const Packet &p) {
  ring[ringHead] = p; ringHead = (ringHead + 1) % RING_N;
  if (ringCount < RING_N) ringCount++;
}
static void bleSend() {
  if (!bleConnected || !dataCh) return;
  for (int n = 0; n < 4 && ringCount > 0; n++) {
    int tail = (ringHead - ringCount + RING_N) % RING_N;
    Packet p = ring[tail];
    if (millis() - p.time_ms > 250) { p.flags |= F_REPLAY; p.crc = crc16((const uint8_t *)&p, 40); }
    dataCh->setValue((const uint8_t *)&p, sizeof(p));
    if (!dataCh->notify()) break;     // stack busy: try again next loop
    ringCount--;
  }
}

// ======================================================================
void setup() {
  Serial.begin(115200);
  prefs.begin("carlog", false);
  loadCal();
  pinMode(PIN_ICM_CS, OUTPUT); digitalWrite(PIN_ICM_CS, HIGH);
  pinMode(PIN_BNO_CS, OUTPUT); digitalWrite(PIN_BNO_CS, HIGH);
  SPI.begin(18, 19, 23);
  Serial2.setRxBufferSize(2048);    // room for ~1 s of GPS data if the loop is busy
  Serial2.begin(115200, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  gpsConfigure();
  icmPresent = icmBegin();
  if (!icmPresent) Serial.println("body IMU missing - running without it");
  bnoPresent = bnoBegin();
  bleBegin();
  bodyLastUs = micros();
  Serial.println("CarLogger ready");
}

void loop() {
  static uint32_t lastPacket = 0, lastPrint = 0;
  uint32_t nowUs = micros();

  gpsPoll();
  if (gpsNew) headingGpsFix();

  if (nowUs - bodyLastUs >= BODY_US) {
    float dt = (nowUs - bodyLastUs) * 1e-6f; bodyLastUs = nowUs;
    if (icmPresent) bodyUpdate(fminf(dt, 0.02f));
  }
  steerPoll();

  int c = pendingCmd; if (c >= 0) { pendingCmd = -1; handleCmd(c); }

  uint32_t now = millis();
  if (now - lastPacket >= PACKET_MS) {
    lastPacket += PACKET_MS; if (now - lastPacket > 200) lastPacket = now;
    Packet p; buildPacket(p); ringPush(p);
  }
  bleSend();

  if (now - lastPrint > 1000) {
    lastPrint = now;
    Serial.printf("gps %s sats %u %.1f km/h | steer %.1f%s | yaw %.1f roll %.1f pitch %.1f | ble %s\n",
                  gps.fix ? "fix" : "no", gps.sats, gps.speedKmh, steerDeg, steerOk ? "" : " (no IMU)",
                  yawUp, roll, pitch, bleConnected ? "on" : "off");
  }
}
