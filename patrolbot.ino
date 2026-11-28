#include <Wire.h>

#define MPU_ADDR     0x68
#define MPU_ADDR2     0x69
#define WHO_AM_I     0x75
#define SMPLRT_DIV   0x19
#define CONFIG       0x1A
#define GYRO_CONFIG  0x1B
#define ACCEL_CONFIG 0x1C
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B

#define SAMPLES 500

const float ACC_SCALE  = 16384.0;  // +/-2 g
const float GYRO_SCALE = 131.0;    // +/-250 deg/s


void writeRegisterIMUS(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR2);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

int16_t readWord() {
  int16_t high = Wire.read();
  int16_t low  = Wire.read();
  return (high << 8) | low;
}

// Reads all 14 data bytes starting at the accelerometer registers
void readSensor(byte addr, int16_t &ax, int16_t &ay, int16_t &az, 
                int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(addr);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, 14, true);

  ax = readWord();
  ay = readWord();
  az = readWord();
  readWord();               // Temperature, skipped
  gx = readWord();
  gy = readWord();
  gz = readWord();
}

void setup() {
  Serial.begin(9600);
  Wire.begin();

  Serial.println("Restarting!");
  // Check that the sensor answers at the expected address
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 not found. Check the wiring and the address.");
    while (true);
  }
  Wire.beginTransmission(MPU_ADDR2);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU60502 not found. Check the wiring and the address.");
    while (true);
  }

  writeRegisterIMUS(PWR_MGMT_1, 0x01);    // Wake up, X-axis gyro clock
  writeRegisterIMUS(SMPLRT_DIV, 0x07);    // 125 Hz sample rate
  writeRegisterIMUS(CONFIG, 0x03);        // Low-pass filter at 44 Hz
  writeRegisterIMUS(GYRO_CONFIG, 0x00);   // +/-250 deg/s
  writeRegisterIMUS(ACCEL_CONFIG, 0x00);  // +/-2 g
  delay(1000);

}

void loop() {
  int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;
  int16_t rawAx2, rawAy2, rawAz2, rawGx2, rawGy2, rawGz2;
  readSensor(MPU_ADDR, rawAx, rawAy, rawAz, rawGx, rawGy, rawGz);
  readSensor(MPU_ADDR2, rawAx2, rawAy2, rawAz2, rawGx2, rawGy2, rawGz2);

  // Subtract the offsets, then convert to g and deg/s
  float ax = (rawAx) / ACC_SCALE;
  float ay = (rawAy) / ACC_SCALE;
  float az = (rawAz) / ACC_SCALE;

  float gx = (rawGx) / GYRO_SCALE;
  float gy = (rawGy) / GYRO_SCALE;
  float gz = (rawGz) / GYRO_SCALE;

  // Subtract the offsets, then convert to g and deg/s
  float ax2 = (rawAx2) / ACC_SCALE;
  float ay2 = (rawAy2) / ACC_SCALE;
  float az2 = (rawAz2) / ACC_SCALE;
           
  float gx2 = (rawGx2) / GYRO_SCALE;
  float gy2 = (rawGy2) / GYRO_SCALE;
  float gz2 = (rawGz2) / GYRO_SCALE;

  // Tilt angles from the accelerometer, valid while the board is not accelerating
  float roll  = atan2(ay, az) * 180.0 / PI;
  float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  float roll2  = atan2(ay2, az2) * 180.0 / PI;
  float pitch2 = atan2(-ax2, sqrt(ay2 * ay2 + az2 * az2)) * 180.0 / PI;

    Serial.print("Acc (g): ");
  Serial.print(ax); Serial.print(", ");
  Serial.print(ay); Serial.print(", ");
  Serial.println(az);

  Serial.print("Gyro (deg/s): ");
  Serial.print(gx); Serial.print(", ");
  Serial.print(gy); Serial.print(", ");
  Serial.println(gz);

  Serial.print("Roll: ");  Serial.print(roll);
  Serial.print("  Pitch: "); Serial.println(pitch);
  Serial.println("---------------------");

  delay(200);
}
