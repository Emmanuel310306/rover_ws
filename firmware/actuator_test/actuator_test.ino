// Linear actuator test - Arduino Mega (also works on Uno)
// Serial Monitor (9600 baud):  1 = extend fully,  0 = back to initial position
// (24-Dec: the WORKING actuator test. rover_base.ino uses the same pins, direction, power and
//  travel time. ROS-side test with rover_base.ino loaded: ros2 run rover_navigation actuator)

const int DIR_PIN = 42;   // to driver DIR1
const int PWM_PIN = 44;   // to driver PWM1

// Seconds the actuator needs for its full travel.
// If it stops before the end, increase this number.
const unsigned long TRAVEL_SECONDS = 50;

// PWM signal for the driver, about 90%. Do not use 255: some drivers
// ignore a signal that is always ON.
const int SPEED = 230;

bool moving = false;
unsigned long startTime = 0;

void setup() {
  pinMode(DIR_PIN, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  analogWrite(PWM_PIN, 0);         // stay still at power-up

  Serial.begin(9600);
  Serial.println("Type 1 to extend, 0 to go back");
}

void loop() {
  if (Serial.available() > 0) {
    char input = Serial.read();

    if (input == '1') {
      Serial.println("Extending...");
      moveActuator(LOW);
    }
    if (input == '0') {
      Serial.println("Going back...");
      moveActuator(HIGH);
    }
  }

  // Switch the actuator off when the travel time is over
  if (moving && millis() - startTime >= TRAVEL_SECONDS * 1000) {
    analogWrite(PWM_PIN, 0);
    moving = false;
    Serial.println("Done");
  }
}

void moveActuator(int direction) {
  analogWrite(PWM_PIN, 0);         // short stop before changing direction
  delay(200);
  digitalWrite(DIR_PIN, direction);
  analogWrite(PWM_PIN, SPEED);     // run
  moving = true;
  startTime = millis();
}
