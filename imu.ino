// Dual MPU6050 strapdown mechanization (naive, unaided).
//
// Pipeline each new sample:
//   raw -> calibrated body-frame accel (g) and gyro (rad/s), averaged across both IMUs
//   -> Mahony attitude update (accel corrects roll/pitch only; yaw is free-running)
//   -> rotate accel to world (ENU-ish, +Z up), subtract gravity
//   -> integrate to velocity and position
//
// This WILL drift (quadratically in position). It is the prediction step for a
// future aided filter, not a standalone navigator.
//
// Both boards are assumed mounted in the same orientation, so their axes are
// averaged directly.
//
// Frames:
//   sensor frame: the MPU6050 silkscreen axes. Sensor +X points UP on this robot.
//   body frame:   robot frame, +Z up, +X forward, +Y left (right-handed).
//   world frame:  +Z up, X/Y = body X/Y at power-on (yaw starts at 0).
// sensorToBody() does the remap. It ASSUMES sensor +Y points forward; if
// forward is a different sensor axis, change it there (keep it right-handed).

#define MPU_ADDR      0x68
#define MPU_ADDR2     0x69
#define SMPLRT_DIV    0x19
#define CONFIG        0x1A
#define GYRO_CONFIG   0x1B
#define ACCEL_CONFIG  0x1C
#define INT_PIN_CFG   0x37
#define INT_ENABLE    0x38
#define INT_STATUS    0x3A
#define ACCEL_XOUT_H  0x3B
#define PWR_MGMT_1    0x6B

#define ACC_LSB_PER_G    16384.0f   // +/-2 g
#define GYRO_LSB_PER_DPS 131.0f     // +/-250 deg/s
#define GRAVITY_MS2      9.80665f
#define DEG2RAD          0.01745329f
#define RAD2DEG          57.2957795f

#define IMU_SAMPLE_HZ     125.0f
#define IMU_WARMUP_MS     1000UL   // gyro bias settles as the die warms; 30-60 s is better
#define CAL_SAMPLES       625       // 5 s at 125 Hz, each a fresh sample
#define CAL_GYRO_STD_MAX  30.0f     // LSB (~0.23 deg/s). Above this the bot moved.
#define CAL_ACC_STD_MAX   200.0f    // LSB (~0.012 g)

// Mahony gains
#define MAHONY_KP         1.0f
#define MAHONY_KI         0.02f
#define ACC_GATE_G        0.05f     // only trust accel for tilt when | |a| - g | < this

// ---- Accelerometer calibration (from a 6-position calibration) ----
// For each axis, place that axis straight up and then straight down, and read the
// "accel mean (g)" that calibrate() prints:
//   bias  = (up + down) / 2
//   scale = (up - down) / 2
// Corrected accel = (raw_g - bias) / scale. Defaults = no correction.
const float ACC_BIAS1[3]  = {0.0f, 0.0f, 0.0f};
const float ACC_SCALE1[3] = {1.0f, 1.0f, 1.0f};
const float ACC_BIAS2[3]  = {0.0f, 0.0f, 0.0f};
const float ACC_SCALE2[3] = {1.0f, 1.0f, 1.0f};

// ---- Outputs (globals so fusion code can read them later) ----
float x = 0, y = 0, z = 0;              // world position, m
float vx = 0, vy = 0, vz = 0;           // world velocity, m/s
float avg_ax = 0, avg_ay = 0, avg_az = 0;  // world linear accel (gravity removed), m/s^2
float body_gx = 0, body_gy = 0, body_gz = 0; // averaged body rates (bias removed), rad/s
float imu_temp_c = 0;                   // average die temperature
float imu_dt = 0;                       // last integration step, s

float qw = 1, qx = 0, qy = 0, qz = 0;   // body -> world
float rest_mag = 1.0f;                  // measured |gravity| at rest, in (calibrated) g
float mahony_bx = 0, mahony_by = 0, mahony_bz = 0; // Mahony integral (residual gyro bias), rad/s

// Gyro bias, raw LSB (float so averaging doesn't truncate)
float gyro_off1[3] = {0, 0, 0};
float gyro_off2[3] = {0, 0, 0};

unsigned long lastUpdateUs = 0;
unsigned long imu_i2c_errors = 0;

// struct RawImu is in imu.h

// sensor -> body axis remap (cyclic permutation, so still right-handed)
void sensorToBody(const float s[3], float b[3]) {
  b[0] = s[1];   // body forward = sensor +Y
  b[1] = s[2];   // body left    = sensor +Z
  b[2] = s[0];   // body up      = sensor +X
}

// ---------------- low level ----------------

void writeRegister(byte addr, byte reg, byte value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

void writeRegisterIMUS(byte reg, byte value) {
  writeRegister(MPU_ADDR, reg, value);
  writeRegister(MPU_ADDR2, reg, value);
}

// Returns 0xFF on bus error
byte readRegister(byte addr, byte reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom(addr, (uint8_t)1, (uint8_t)true) != 1) return 0xFF;
  return Wire.read();
}

bool dataReady(byte addr) {
  byte s = readRegister(addr, INT_STATUS);   // reading clears the flag
  return s != 0xFF && (s & 0x01);
}

int16_t readWord() {
  uint8_t high = Wire.read();
  uint8_t low  = Wire.read();
  return (int16_t)((uint16_t)high << 8 | low);
}

// Reads all 14 data bytes starting at the accelerometer registers.
bool readSensor(byte addr, RawImu &r) {
  Wire.beginTransmission(addr);
  Wire.write(ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) { imu_i2c_errors++; return false; }
  if (Wire.requestFrom(addr, (uint8_t)14, (uint8_t)true) != 14) { imu_i2c_errors++; return false; }
  for (int i = 0; i < 3; i++) r.a[i] = readWord();
  r.t = readWord();
  for (int i = 0; i < 3; i++) r.g[i] = readWord();
  return true;
}

// Block until sensor 1 has a fresh sample, then read both.
bool readBothFresh(RawImu &r1, RawImu &r2) {
  unsigned long t0 = millis();
  while (!dataReady(MPU_ADDR)) {
    if (millis() - t0 > 50) { imu_i2c_errors++; return false; }
  }
  return readSensor(MPU_ADDR, r1) && readSensor(MPU_ADDR2, r2);
}

// ---------------- setup / calibration ----------------

void imu_setup() {
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);   // us; reset bus instead of hanging forever

  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("MPU6050 #1 (0x68) not found. Check wiring/address."));
    while (true);
  }
  Wire.beginTransmission(MPU_ADDR2);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("MPU6050 #2 (0x69) not found. Check wiring/address."));
    while (true);
  }

  writeRegisterIMUS(PWR_MGMT_1, 0x80);    // device reset, known state every boot
  delay(100);
  writeRegisterIMUS(PWR_MGMT_1, 0x01);    // wake, PLL with X-gyro clock
  delay(50);
  writeRegisterIMUS(SMPLRT_DIV, 0x07);    // 1 kHz / (1+7) = 125 Hz
  writeRegisterIMUS(CONFIG, 0x03);        // DLPF ~44 Hz accel / 42 Hz gyro
  writeRegisterIMUS(GYRO_CONFIG, 0x00);   // +/-250 deg/s
  writeRegisterIMUS(ACCEL_CONFIG, 0x00);  // +/-2 g
  writeRegisterIMUS(INT_PIN_CFG, 0x20);   // latch INT until INT_STATUS read
  writeRegisterIMUS(INT_ENABLE, 0x01);    // data-ready interrupt (we poll INT_STATUS)

  Serial.print(F("IMU warm-up "));
  Serial.print(IMU_WARMUP_MS / 1000);
  Serial.println(F(" s..."));
  delay(IMU_WARMUP_MS);

  while (!calibrate()) {
    Serial.println(F("Motion detected during calibration, retrying..."));
    delay(1000);
  }

  imu_reset_nav();
}

// Gyro bias only. Accel is NOT zeroed (that would erase gravity and hide tilt);
// instead the measured gravity vector sets the initial attitude.
bool calibrate() {
  long sG1[3] = {0}, sG2[3] = {0}, sA1[3] = {0}, sA2[3] = {0};
  float qG1[3] = {0}, qA1[3] = {0};      // sum of squares of deviations (stillness check)
  int16_t refG[3], refA[3];
  RawImu r1, r2;

  Serial.println(F("Calibrating... keep the robot still."));

  int n = 0;
  while (n < CAL_SAMPLES) {
    if (!readBothFresh(r1, r2)) continue;
    if (n == 0) for (int i = 0; i < 3; i++) { refG[i] = r1.g[i]; refA[i] = r1.a[i]; }
    for (int i = 0; i < 3; i++) {
      sG1[i] += r1.g[i]; sG2[i] += r2.g[i];
      sA1[i] += r1.a[i]; sA2[i] += r2.a[i];
      float dg = r1.g[i] - refG[i], da = r1.a[i] - refA[i];
      qG1[i] += dg * dg; qA1[i] += da * da;
    }
    n++;
  }

  // Stillness check on sensor 1 (shifted variance)
  /*
  for (int i = 0; i < 3; i++) {
    float mg = (float)sG1[i] / n - refG[i];
    float ma = (float)sA1[i] / n - refA[i];
    float sdg = sqrt(max(qG1[i] / n - mg * mg, 0.0f));
    float sda = sqrt(max(qA1[i] / n - ma * ma, 0.0f));
    if (sdg > CAL_GYRO_STD_MAX || sda > CAL_ACC_STD_MAX) return false;
  }
  */

  float a1[3], a2[3], gs[3], g0[3];
  for (int i = 0; i < 3; i++) {
    gyro_off1[i] = (float)sG1[i] / n;
    gyro_off2[i] = (float)sG2[i] / n;
    a1[i] = ((float)sA1[i] / n / ACC_LSB_PER_G - ACC_BIAS1[i]) / ACC_SCALE1[i];
    a2[i] = ((float)sA2[i] / n / ACC_LSB_PER_G - ACC_BIAS2[i]) / ACC_SCALE2[i];
    gs[i] = 0.5f * (a1[i] + a2[i]);
  }
  sensorToBody(gs, g0);

  rest_mag = sqrt(g0[0] * g0[0] + g0[1] * g0[1] + g0[2] * g0[2]);

  // Initial attitude: shortest rotation taking measured "up" (body) onto world +Z.
  // q = normalize(1 + u.z, u x z_hat) = normalize(1 + uz, uy, -ux, 0). Yaw is arbitrary (0).
  float ux = g0[0] / rest_mag, uy = g0[1] / rest_mag, uz = g0[2] / rest_mag;
  if (uz < -0.999f) {           // upside down: 180 deg about X
    qw = 0; qx = 1; qy = 0; qz = 0;
  } else {
    qw = 1 + uz; qx = uy; qy = -ux; qz = 0;
    float qn = sqrt(qw * qw + qx * qx + qy * qy);
    qw /= qn; qx /= qn; qy /= qn;
  }
  mahony_bx = mahony_by = mahony_bz = 0;

  // Print everything you need (sensor frame, uncorrected, for the 6-position cal) for the 6-position accel cal and sanity checks
  Serial.println(F("Calibration done."));
  Serial.print(F("Gyro bias #1 (deg/s): "));
  for (int i = 0; i < 3; i++) { Serial.print(gyro_off1[i] / GYRO_LSB_PER_DPS, 4); Serial.print(' '); }
  Serial.print(F("\nGyro bias #2 (deg/s): "));
  for (int i = 0; i < 3; i++) { Serial.print(gyro_off2[i] / GYRO_LSB_PER_DPS, 4); Serial.print(' '); }
  Serial.print(F("\nAccel mean #1 raw (g): "));
  for (int i = 0; i < 3; i++) { Serial.print((float)sA1[i] / n / ACC_LSB_PER_G, 4); Serial.print(' '); }
  Serial.print(F("\nAccel mean #2 raw (g): "));
  for (int i = 0; i < 3; i++) { Serial.print((float)sA2[i] / n / ACC_LSB_PER_G, 4); Serial.print(' '); }
  Serial.print(F("\n|g| at rest (cal g): "));
  Serial.println(rest_mag, 4);
  return true;
}

// Zero position/velocity and restart timing (attitude kept).
void imu_reset_nav() {
  x = y = z = 0;
  vx = vy = vz = 0;
  lastUpdateUs = micros();
}

// ---------------- per-sample update ----------------

// Call as often as possible. Returns true if a new sample was integrated.
bool update_loc_values(bool do_print) {
  if (!dataReady(MPU_ADDR)) return false;
  unsigned long nowUs = micros();

  RawImu r1, r2;
  if (!readSensor(MPU_ADDR, r1) || !readSensor(MPU_ADDR2, r2)) return false;

  float dt = (nowUs - lastUpdateUs) * 1e-6f;
  lastUpdateUs = nowUs;
  // If we stalled (serial print, I2C reset), don't take one giant Euler step.
  if (dt <= 0 || dt > 0.1f) dt = 1.0f / IMU_SAMPLE_HZ;
  imu_dt = dt;

  // Calibrated per-sensor values: accel in g, gyro in deg/s
  float a1[3], a2[3], w1[3], w2[3];
  for (int i = 0; i < 3; i++) {
    a1[i] = (r1.a[i] / ACC_LSB_PER_G - ACC_BIAS1[i]) / ACC_SCALE1[i];
    a2[i] = (r2.a[i] / ACC_LSB_PER_G - ACC_BIAS2[i]) / ACC_SCALE2[i];
    w1[i] = (r1.g[i] - gyro_off1[i]) / GYRO_LSB_PER_DPS;
    w2[i] = (r2.g[i] - gyro_off2[i]) / GYRO_LSB_PER_DPS;
  }
  imu_temp_c = 0.5f * (r1.t + r2.t) / 340.0f + 36.53f;

  // Naive average of the two (same mounting orientation), then remap to body frame
  float fs[3], ws[3], fb[3], wb[3];
  for (int i = 0; i < 3; i++) {
    fs[i] = 0.5f * (a1[i] + a2[i]);             // specific force, g
    ws[i] = 0.5f * (w1[i] + w2[i]) * DEG2RAD;   // rate, rad/s
  }
  sensorToBody(fs, fb);
  sensorToBody(ws, wb);
  float fx = fb[0], fy = fb[1], fz = fb[2];
  float wx = wb[0], wy = wb[1], wz = wb[2];
  body_gx = wx; body_gy = wy; body_gz = wz;

  // ---- Mahony attitude update ----
  float fn = sqrt(fx * fx + fy * fy + fz * fz);
  if (fn > 0 && fabs(fn - rest_mag) < ACC_GATE_G) {
    // Predicted "up" in body frame = third row of R(body->world)
    float ux_ = 2 * (qx * qz - qw * qy);
    float uy_ = 2 * (qw * qx + qy * qz);
    float uz_ = qw * qw - qx * qx - qy * qy + qz * qz;
    float nx = fx / fn, ny = fy / fn, nz = fz / fn;
    // error = measured x predicted
    float ex = ny * uz_ - nz * uy_;
    float ey = nz * ux_ - nx * uz_;
    float ez = nx * uy_ - ny * ux_;
    mahony_bx += MAHONY_KI * ex * dt;
    mahony_by += MAHONY_KI * ey * dt;
    mahony_bz += MAHONY_KI * ez * dt;   // ~0 for a level bot: yaw unobservable from gravity
    wx += MAHONY_KP * ex;
    wy += MAHONY_KP * ey;
    wz += MAHONY_KP * ez;
  }
  wx += mahony_bx; wy += mahony_by; wz += mahony_bz;

  float dw = 0.5f * (-qx * wx - qy * wy - qz * wz);
  float dx = 0.5f * ( qw * wx + qy * wz - qz * wy);
  float dy = 0.5f * ( qw * wy - qx * wz + qz * wx);
  float dz = 0.5f * ( qw * wz + qx * wy - qy * wx);
  qw += dw * dt; qx += dx * dt; qy += dy * dt; qz += dz * dt;
  float qn = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  qw /= qn; qx /= qn; qy /= qn; qz /= qn;

  // ---- body -> world, remove gravity (world +Z up) ----
  avg_ax = ((1 - 2 * (qy * qy + qz * qz)) * fx + 2 * (qx * qy - qw * qz) * fy + 2 * (qx * qz + qw * qy) * fz) * GRAVITY_MS2;
  avg_ay = (2 * (qx * qy + qw * qz) * fx + (1 - 2 * (qx * qx + qz * qz)) * fy + 2 * (qy * qz - qw * qx) * fz) * GRAVITY_MS2;
  avg_az = (2 * (qx * qz - qw * qy) * fx + 2 * (qy * qz + qw * qx) * fy + (1 - 2 * (qx * qx + qy * qy)) * fz - rest_mag) * GRAVITY_MS2;

  // ---- integrate ----
  x += vx * dt + 0.5f * avg_ax * dt * dt;
  y += vy * dt + 0.5f * avg_ay * dt * dt;
  z += vz * dt + 0.5f * avg_az * dt * dt;
  vx += avg_ax * dt;
  vy += avg_ay * dt;
  vz += avg_az * dt;

  if (do_print) {
    Serial.print(F("S1 acc(g) "));
    Serial.print(a1[0]); Serial.print(' '); Serial.print(a1[1]); Serial.print(' '); Serial.print(a1[2]);
    Serial.print(F("  gyro(dps) "));
    Serial.print(w1[0]); Serial.print(' '); Serial.print(w1[1]); Serial.print(' '); Serial.println(w1[2]);
    Serial.print(F("S2 acc(g) "));
    Serial.print(a2[0]); Serial.print(' '); Serial.print(a2[1]); Serial.print(' '); Serial.print(a2[2]);
    Serial.print(F("  gyro(dps) "));
    Serial.print(w2[0]); Serial.print(' '); Serial.print(w2[1]); Serial.print(' '); Serial.println(w2[2]);
  }
  return true;
}

// Euler angles (deg) from the quaternion, ZYX convention, world +Z up.
void get_euler_deg(float &roll, float &pitch, float &yaw) {
  roll  = atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)) * RAD2DEG;
  float s = 2 * (qw * qy - qz * qx);
  pitch = (fabs(s) >= 1 ? copysign(90.0f, s) : asin(s) * RAD2DEG);
  yaw   = atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)) * RAD2DEG;
}

void display_loc_values() {
  float r, p, yw;
  get_euler_deg(r, p, yw);
  Serial.print(F("RPY(deg): "));
  Serial.print(r); Serial.print(' '); Serial.print(p); Serial.print(' '); Serial.println(yw);
  Serial.print(F("POS: "));
  Serial.print(x); Serial.print(", "); Serial.print(y); Serial.print(", "); Serial.println(z);
  Serial.print(F("VEL: "));
  Serial.print(vx); Serial.print(", "); Serial.print(vy); Serial.print(", "); Serial.println(vz);
  Serial.print(F("ACC: "));
  Serial.print(avg_ax); Serial.print(", "); Serial.print(avg_ay); Serial.print(", "); Serial.println(avg_az);
  Serial.print(F("dt(ms): ")); Serial.print(imu_dt * 1000, 2);
  Serial.print(F("  T(C): ")); Serial.print(imu_temp_c, 1);
  Serial.print(F("  i2c err: ")); Serial.println(imu_i2c_errors);
}
