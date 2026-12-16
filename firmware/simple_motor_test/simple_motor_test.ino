/*
  simple_motor_test.ino  -  the SIMPLEST possible BTS7960 motor test (no encoders, no typing)

  Wiring:
    LEFT  BTS7960: RPWM -> 5,  LPWM -> 6,  R_EN -> 22, L_EN -> 22, VCC -> 5V, GND -> GND
    RIGHT BTS7960: RPWM -> 9,  LPWM -> 10, R_EN -> 23, L_EN -> 23, VCC -> 5V, GND -> GND
    Both drivers:  B+ -> battery +12 V, B- -> battery -,  M+ / M- -> motors

  !! Wheels in the air. Battery ON. !!

  After upload it runs this sequence automatically, then repeats when you press Enter
  in the Serial Monitor (115200 baud):

    1. LEFT  forward   (slowly faster: power 60 -> 200, then 3 s at 200)
    2. LEFT  backward
    3. RIGHT forward
    4. RIGHT backward
    5. BOTH  forward at FULL power (255) for 2 s

  While a step runs, measure with a multimeter (DC volts) between M+ and M- of that driver:
     about 12 V (or -12 V)  -> driver works. If the motor still does not turn: motor wiring/motor.
     about 0 V              -> driver gets no signal/power: check B+/B-, VCC, GND, EN and PWM wires.
*/

const uint8_t L_RPWM = 5, L_LPWM = 6,  L_EN = 22;
const uint8_t R_RPWM = 9, R_LPWM = 10, R_EN = 23;

void allOff() {
  analogWrite(L_RPWM, 0); analogWrite(L_LPWM, 0);
  analogWrite(R_RPWM, 0); analogWrite(R_LPWM, 0);
}

// drive one pin with PWM while the partner pin stays 0
void runStep(const char *name, uint8_t pwmPin, uint8_t zeroPin, uint8_t enPin) {
  Serial.println();
  Serial.print(F(">>> ")); Serial.println(name);
  Serial.print(F("    EN pin ")); Serial.print(enPin); Serial.print(F(" = HIGH (5V),  PWM pin "));
  Serial.print(pwmPin); Serial.print(F(" = ON,  pin ")); Serial.print(zeroPin); Serial.println(F(" = 0"));
  analogWrite(zeroPin, 0);
  for (int p = 60; p <= 200; p += 20) {            // ramp up slowly
    analogWrite(pwmPin, p);
    Serial.print(F("    power ")); Serial.println(p);
    delay(400);
  }
  Serial.println(F("    holding power 200 for 3 s ... measure M+ / M- now"));
  delay(3000);
  analogWrite(pwmPin, 0);
  Serial.println(F("    off"));
  delay(1000);                                      // let the motor stop before reversing
}

void sequence() {
  Serial.println(F("\n================ MOTOR TEST START ================"));
  runStep("1. LEFT  side, direction A (RPWM)", L_RPWM, L_LPWM, L_EN);
  runStep("2. LEFT  side, direction B (LPWM)", L_LPWM, L_RPWM, L_EN);
  runStep("3. RIGHT side, direction A (RPWM)", R_RPWM, R_LPWM, R_EN);
  runStep("4. RIGHT side, direction B (LPWM)", R_LPWM, R_RPWM, R_EN);

  Serial.println(F("\n>>> 5. BOTH sides FULL power (255) for 2 s"));
  analogWrite(L_LPWM, 0); analogWrite(R_LPWM, 0);
  analogWrite(L_RPWM, 255); analogWrite(R_RPWM, 255);
  delay(2000);
  allOff();
  Serial.println(F("    off"));

  Serial.println(F("================ MOTOR TEST END ================"));
  Serial.println(F("Which steps moved a wheel? Press Enter to run again."));
}

void setup() {
  Serial.begin(115200);
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT); pinMode(L_EN, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT); pinMode(R_EN, OUTPUT);
  allOff();
  digitalWrite(L_EN, HIGH);      // both enable pins ON for the whole test
  digitalWrite(R_EN, HIGH);
  delay(2000);                   // time to open the Serial Monitor
  sequence();
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    sequence();
  }
}
