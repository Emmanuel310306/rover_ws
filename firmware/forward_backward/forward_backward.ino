/*
  forward_backward.ino  -  ALL 4 motors: forward 3 s -> stop 1 s -> backward 3 s -> stop 1 s -> repeat

  Wiring:
    LEFT  BTS7960: RPWM -> 5,  LPWM -> 6,  R_EN + L_EN -> 22, VCC -> 5V, GND -> GND
    RIGHT BTS7960: RPWM -> 9,  LPWM -> 10, R_EN + L_EN -> 23, VCC -> 5V, GND -> GND
    B+ / B- -> 12 V battery,  M+ / M- -> motors

  Wheels in the air for the first test!  Change SPEED (0..255) below.
*/

const int SPEED = 150;            // 0 = stop, 255 = full speed

const int L_RPWM = 5,  L_LPWM = 6,  L_EN = 22;
const int R_RPWM = 9,  R_LPWM = 10, R_EN = 23;

void forward(int speed) {
  analogWrite(L_LPWM, 0);  analogWrite(L_RPWM, speed);
  analogWrite(R_LPWM, 0);  analogWrite(R_RPWM, speed);
}

void backward(int speed) {
  analogWrite(L_RPWM, 0);  analogWrite(L_LPWM, speed);
  analogWrite(R_RPWM, 0);  analogWrite(R_LPWM, speed);
}

void stopMotors() {
  analogWrite(L_RPWM, 0);  analogWrite(L_LPWM, 0);
  analogWrite(R_RPWM, 0);  analogWrite(R_LPWM, 0);
}

void setup() {
  Serial.begin(115200);
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT); pinMode(L_EN, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT); pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);       // switch both drivers ON
  digitalWrite(R_EN, HIGH);
  stopMotors();
  delay(2000);
}

void loop() {
  Serial.println("FORWARD");
  forward(SPEED);
  delay(3000);

  Serial.println("STOP");
  stopMotors();
  delay(1000);

  Serial.println("BACKWARD");
  backward(SPEED);
  delay(3000);

  Serial.println("STOP");
  stopMotors();
  delay(1000);
}
