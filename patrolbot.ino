#include <Wire.h>
// #include <AltSoftSerial.h>  // GPS disabled
// #include <TinyGPS++.h>     // GPS disabled
#include "imu.h"


int state = 0;
unsigned long startStateT;
#define NUM_STATES 4
unsigned long state_lengths[NUM_STATES] = {3, 3, 3, 600};  // seconds

unsigned long last_print;

void setup() {
  Serial.begin(115200);
  driving_setup();       // servos stopped during IMU calibration
  water_setup();

  Serial.println("Restarting!");
  // gps_setup();
  //
  imu_setup();
  last_print = millis();
  startStateT = millis();
}

/* states
 * 0 = initial
 *
 *
 *
 *
 *
*/
int numSquirts = 0;
void loop() {
  //bool do_print = millis() - last_print > 1000;
  if(numSquirts < 20){
    squirt(true);
    delay(300);
    squirt(false);
    delay(300);
    numSquirts += 1;
  }
  // drive based on state
  // /*
  /*
  if(state == 0) drive(1.0);
  else if(state == 1) drive(0.0);
  else if(state == 2) drive(-1.0);
  else drive(0.0);
  // update state
  */
  
  /*
  if(state < NUM_STATES - 1 && millis() - startStateT > 1000UL * state_lengths[state]){
    startStateT = millis();
    state += 1;
  }
  */

  // Only counts as "printed" once a fresh IMU sample was actually integrated
  /* *
  bool got_sample = update_loc_values(do_print);
  // update_gps(false);

  if (do_print && got_sample){
    display_loc_values();
    last_print = millis();
  }
  */

}
