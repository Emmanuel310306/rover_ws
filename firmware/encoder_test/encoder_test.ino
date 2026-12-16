/*
  encoder_test.ino  -  ENCODER-ONLY test for the Arduino Mega (motors are NOT driven)

  Wiring (same as rover_base.ino):
    left-front  encoder: CHANNEL A -> pin 2,  CHANNEL B -> pin 3
    right-front encoder: CHANNEL A -> pin 18, CHANNEL B -> pin 19
    both encoders: VCC -> 5V, GND -> GND        (OUT1/OUT2 = motor power, NOT to the Arduino)

  How to use:
    1. Upload, open Serial Monitor at 115200 baud, line ending "Newline".
    2. Type  r  + Enter  -> both counts reset to 0.
    3. Turn a wheel exactly ONE full turn by hand (put a tape mark on it).
    4. Read the count. That number = counts per wheel revolution (x4 quadrature).
       counts_per_motor_rev = that number / 52.1   (gear ratio)
    5. Turn the wheel FORWARD: the count should go UP (+). If it goes down, that side
       needs INVERT_..._ENCODER = true in rover_base.ino.

  Output every 0.2 s:
    LEFT: count  turns  rpm   |   RIGHT: count  turns  rpm
*/

const uint8_t ENC_L_A = 2, ENC_L_B = 3;
const uint8_t ENC_R_A = 18, ENC_R_B = 19;

// Used only to print "turns" and "rpm". Put your measured value here.
const float COUNTS_PER_WHEEL_REV = 2500.8;

volatile long ticksL = 0, ticksR = 0;
volatile uint8_t stateL = 0, stateR = 0;
volatile unsigned long errorsL = 0, errorsR = 0;   // impossible jumps = noise / bad wiring
const int8_t QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

void isrLeft() {
  uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  uint8_t idx = (stateL << 2) | s;
  if (idx == 3 || idx == 6 || idx == 9 || idx == 12) errorsL++;   // both channels changed at once
  ticksL += QDEC[idx];
  stateL = s;
}
void isrRight() {
  uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  uint8_t idx = (stateR << 2) | s;
  if (idx == 3 || idx == 6 || idx == 9 || idx == 12) errorsR++;
  ticksR += QDEC[idx];
  stateR = s;
}

long lastL = 0, lastR = 0;
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  stateL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  stateR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrRight, CHANGE);
  Serial.println(F("Encoder test. Type r + Enter to reset. Turn a wheel 1 full turn."));
  lastPrint = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      noInterrupts(); ticksL = ticksR = 0; errorsL = errorsR = 0; interrupts();
      lastL = lastR = 0;
      Serial.println(F("--- reset to 0 ---"));
    }
  }

  unsigned long now = millis();
  if (now - lastPrint >= 200) {
    float dt = (now - lastPrint) / 1000.0;
    lastPrint = now;
    noInterrupts();
    long l = ticksL, r = ticksR;
    unsigned long eL = errorsL, eR = errorsR;
    interrupts();
    float rpmL = (l - lastL) / COUNTS_PER_WHEEL_REV / dt * 60.0;
    float rpmR = (r - lastR) / COUNTS_PER_WHEEL_REV / dt * 60.0;
    lastL = l; lastR = r;

    Serial.print(F("LEFT: "));  Serial.print(l);
    Serial.print(F("  turns ")); Serial.print(l / COUNTS_PER_WHEEL_REV, 3);
    Serial.print(F("  rpm "));   Serial.print(rpmL, 1);
    Serial.print(F("   |   RIGHT: ")); Serial.print(r);
    Serial.print(F("  turns ")); Serial.print(r / COUNTS_PER_WHEEL_REV, 3);
    Serial.print(F("  rpm "));   Serial.print(rpmR, 1);
    if (eL || eR) { Serial.print(F("   (errors L/R: ")); Serial.print(eL); Serial.print('/'); Serial.print(eR); Serial.print(')'); }
    Serial.println();
  }
}
