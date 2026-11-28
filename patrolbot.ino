#include <Wire.h>
#include <AltSoftSerial.h>
#include <TinyGPS++.h>
#include "imu.h"



unsigned long last_print;
void setup() {
  Serial.begin(115200);

  Serial.println("Restarting!");
  gps_setup();
  imu_setup();
  last_print = millis();

}

void loop() {
  bool do_print = millis() - last_print > 1000;

  // Only counts as "printed" once a fresh IMU sample was actually integrated
  bool got_sample = update_loc_values(do_print);
  update_gps(false);

  if (do_print && got_sample){
    display_loc_values();
    last_print = millis();
  }

}
