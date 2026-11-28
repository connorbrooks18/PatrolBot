#define WATERSWITCH 2

// FS90R continuous rotation: 180 full forward, 90 stationary, 0 full backward



void water_setup(){

  pinMode(WATERSWITCH, OUTPUT);

}

// dir: -1.0 (full backward) .. 0 (stop) .. 1.0 (full forward)
void squirt(bool t){
  if(t){
    digitalWrite(WATERSWITCH, HIGH);
  } else {
    digitalWrite(WATERSWITCH, LOW);
  }
}
