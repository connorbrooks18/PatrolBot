#include <Wire.h>
#include <SoftwareSerial.h>
#include <TinyGPS++.h>

#define MPU_ADDR     0x68
#define MPU_ADDR2     0x69
#define SMPLRT_DIV   0x19
#define CONFIG       0x1A
#define GYRO_CONFIG  0x1B
#define ACCEL_CONFIG 0x1C
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B

#define GPS_TX_PIN 5
#define GPS_RX_PIN 4


#define ACC_SCALE 16384.0;  // +/-2 g
#define GYRO_SCALE 131.0;    // +/-250 deg/s

SoftwareSerial gpsSerialPort(GPS_RX_PIN, GPS_TX_PIN);
TinyGPSPlus gpsModule;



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


void displayGPSData() {
  if (gpsModule.location.isValid()) {
    Serial.print("Latitude: ");
    Serial.println(gpsModule.location.lat(), 6); //print latitude
    Serial.print("Longitude: ");
    Serial.println(gpsModule.location.lng(), 6); //print longitude
    Serial.print("Altitude: ");
    Serial.println(gpsModule.altitude.meters()); //print altitude
  } else {
    Serial.println("Location: Unavailable");
  }
  Serial.print("Current Date: ");
  if (gpsModule.date.isValid()) {
    Serial.print(gpsModule.date.month());
    Serial.print("/");
    Serial.print(gpsModule.date.day());
    Serial.print("/");
    Serial.println(gpsModule.date.year());
  }
  else {
    Serial.println("Date Unavailable");
  }

  Serial.print("Current Time: ");
  if (gpsModule.time.isValid()) {
    if (gpsModule.time.hour() < 10) Serial.print("0");
    Serial.print(gpsModule.time.hour());
    Serial.print(":");
    if (gpsModule.time.minute() < 10) Serial.print("0");
    Serial.print(gpsModule.time.minute());
    Serial.print(":");
    if (gpsModule.time.second() < 10) Serial.print("0");
    Serial.print(gpsModule.time.second());
    Serial.print(".");
    if (gpsModule.time.centisecond() < 10) Serial.print("0");
    Serial.println(gpsModule.time.centisecond());
  } else {
    Serial.println("Unavailable");
  }

  Serial.println();
}

void setup() {
  Serial.begin(9600);
  gpsSerialPort.begin(9600);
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

/*
  Serial.println("SENSOR 1");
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

  Serial.println("SENSOR 2");
    Serial.print("Acc (g): ");
  Serial.print(ax2); Serial.print(", ");
  Serial.print(ay2); Serial.print(", ");
  Serial.println(az);

  Serial.print("Gyro (deg/s): ");
  Serial.print(gx2); Serial.print(", ");
  Serial.print(gy2); Serial.print(", ");
  Serial.println(gz2);

  Serial.print("Roll: ");  Serial.print(roll2);
  Serial.print("  Pitch: "); Serial.println(pitch2);
  Serial.println("---------------------");
  delay(200);
*/
  while (gpsSerialPort.available() > 0) {
    if (gpsModule.encode(gpsSerialPort.read())) {
      displayGPSData();
      delay(1000);
    }
  }

}
