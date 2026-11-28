/* GPS disabled for now (AltSoftSerial uses Timer1, which conflicts with Servo.h).
// GPS on AltSoftSerial instead of SoftwareSerial.
// SoftwareSerial disables interrupts for ~1 ms per received byte, which stalled
// the interrupt-driven I2C (Wire) reads of the IMUs during each NMEA burst.
// AltSoftSerial uses Timer1 input capture, so interrupts stay enabled.
//
// Pins are FIXED by the library on the Uno:
//   GPS TX -> Uno pin 8 (RX)
//   GPS RX -> Uno pin 9 (TX)
//   Pin 10 loses PWM (Timer1). Don't use pins 9/10 for motor PWM.

AltSoftSerial gpsSerialPort;
TinyGPSPlus gpsModule;

void gps_setup(){
  gpsSerialPort.begin(9600);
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

void update_gps(bool do_print){
  while (gpsSerialPort.available() > 0) {
    if (gpsModule.encode(gpsSerialPort.read())) {
      if (do_print) displayGPSData();
      //delay(1000);
    }
  }

}

*/
