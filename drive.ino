#include <Servo.h>

#define SERVO1 10
#define SERVO2 11

// FS90R continuous rotation: 180 full forward, 90 stationary, 0 full backward

Servo leftServo;
Servo rightServo;

void driving_setup(){
  leftServo.attach(SERVO1);
  rightServo.attach(SERVO2);
  leftServo.write(90);
  rightServo.write(90);
}

// dir: -1.0 (full backward) .. 0 (stop) .. 1.0 (full forward)
void drive(float dir){
  dir = constrain(dir, -1.0, 1.0);
  leftServo.write(90 + dir * 90);
  rightServo.write(90 - dir * 90);  // mirrored mount
}
