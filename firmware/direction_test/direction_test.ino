/*
  direction_test.ino  -  AUTOMATIC motor direction check (no typing needed)

  !! Put the rover on a box so NO wheel touches the ground, battery ON !!

  What it does, by itself, after upload:
    1. waits 5 seconds
    2. LEFT  side forward for 2 seconds  -> prints if the left  motor direction is OK
    3. RIGHT side forward for 2 seconds  -> prints if the right motor direction is OK
    4. BOTH  sides forward for 2 seconds
    5. stops and prints which settings to use in rover_base.ino / esp1.ino
  To run it again: press the RESET button on the Arduino (or reopen the Serial Monitor).

  Serial Monitor: 115200 baud. You only READ, nothing to type.

  The ENCODER settings below are already checked (turning a wheel forward by hand counts UP).
  So the encoder tells us which way the motor really turns:
    count goes UP   -> motor turns forward  -> motor setting OK
    count goes DOWN -> motor turns backward -> flip that MOTOR setting
  Also LOOK at the wheels: they must turn FORWARD (the way the rover drives forward).
*/

// ---------------- same pins as rover_base.ino ----------------
const uint8_t L_RPWM = 5,  L_LPWM = 6,  L_EN = 22;
const uint8_t R_RPWM = 9,  R_LPWM = 10, R_EN = 23;
const uint8_t ENC_L_A = 2,  ENC_L_B = 3;
const uint8_t ENC_R_A = 18, ENC_R_B = 19;

// ---------------- SAME settings as rover_base.ino / esp1.ino ----------------
const bool INVERT_LEFT_MOTOR    = false;
const bool INVERT_RIGHT_MOTOR   = false;
const bool INVERT_LEFT_ENCODER  = false;   // checked 16-Dec: forward by hand counts UP
const bool INVERT_RIGHT_ENCODER = true;

const int POWER = 100;          // 0..255  (raise to 150 if the wheels only hum)
const unsigned long RUN_MS = 2000;
const long MIN_COUNTS = 100;    // fewer counts than this = "did not turn"

// ---------------- encoders ----------------
volatile long ticksL = 0, ticksR = 0;
volatile uint8_t stateL = 0, stateR = 0;
const int8_t QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};
void isrLeft()  { uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B); ticksL += QDEC[(stateL << 2) | s]; stateL = s; }
void isrRight() { uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B); ticksR += QDEC[(stateR << 2) | s]; stateR = s; }
long countL() { noInterrupts(); long t = ticksL; interrupts(); return INVERT_LEFT_ENCODER  ? -t : t; }
long countR() { noInterrupts(); long t = ticksR; interrupts(); return INVERT_RIGHT_ENCODER ? -t : t; }

// ---------------- motors ----------------
void setMotor(uint8_t rpwm, uint8_t lpwm, int power, bool invert) {
  power = constrain(power, -255, 255);
  if (invert) power = -power;
  if (power >= 0) { analogWrite(lpwm, 0); analogWrite(rpwm, power); }
  else            { analogWrite(rpwm, 0); analogWrite(lpwm, -power); }
}
void setLeft(int p)  { setMotor(L_RPWM, L_LPWM, p, INVERT_LEFT_MOTOR); }
void setRight(int p) { setMotor(R_RPWM, R_LPWM, p, INVERT_RIGHT_MOTOR); }
void stopAll() { setLeft(0); setRight(0); }

// result per side: +1 forward OK, -1 backward (flip), 0 did not turn
int verdict(long counts) {
  if (counts >  MIN_COUNTS) return +1;
  if (counts < -MIN_COUNTS) return -1;
  return 0;
}

int runTest(const char *name, bool left, bool right) {
  Serial.print(F("\n>>> ")); Serial.print(name); Serial.println(F(" FORWARD for 2 s ... watch the wheels"));
  long l0 = countL(), r0 = countR();
  if (left)  setLeft(POWER);
  if (right) setRight(POWER);
  unsigned long t0 = millis();
  while (millis() - t0 < RUN_MS) {
    Serial.print(F("    LEFT ")); Serial.print(countL() - l0);
    Serial.print(F("   RIGHT ")); Serial.println(countR() - r0);
    delay(250);
  }
  stopAll();
  long dl = countL() - l0, dr = countR() - r0;
  Serial.print(F("    moved: LEFT ")); Serial.print(dl); Serial.print(F(" counts, RIGHT ")); Serial.println(dr);
  delay(1500);
  if (left && !right)  return verdict(dl);
  if (right && !left)  return verdict(dr);
  return 0;
}

void report(const char *side, const char *setting, bool current, int v) {
  Serial.print(side);
  if (v > 0)      { Serial.print(F(" OK      -> keep  ")); Serial.print(setting); Serial.println(current ? F(" = true;") : F(" = false;")); }
  else if (v < 0) { Serial.print(F(" WRONG (turned backward) -> change to  ")); Serial.print(setting); Serial.println(current ? F(" = false;") : F(" = true;")); }
  else            { Serial.println(F(" DID NOT TURN -> check battery / EN wire / motor wires, or raise POWER")); }
}

void setup() {
  Serial.begin(115200);
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT); pinMode(L_EN, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT); pinMode(R_EN, OUTPUT);
  stopAll();
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  stateL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  stateR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrRight, CHANGE);

  Serial.println(F("\n=== DIRECTION TEST ===  wheels IN THE AIR, battery ON"));
  for (int i = 5; i > 0; i--) { Serial.print(F("starting in ")); Serial.println(i); delay(1000); }

  int vl = runTest("LEFT side", true, false);
  int vr = runTest("RIGHT side", false, true);
  runTest("BOTH sides", true, true);

  Serial.println(F("\n================ RESULT ================"));
  report("LEFT  motor:", "INVERT_LEFT_MOTOR ", INVERT_LEFT_MOTOR,  vl);
  report("RIGHT motor:", "INVERT_RIGHT_MOTOR", INVERT_RIGHT_MOTOR, vr);
  Serial.println(F("Also check with your EYES that the wheels turned FORWARD."));
  Serial.println(F("Put these values in rover_base.ino (or esp1.ino), upload it, then use ROS."));
  Serial.println(F("Press RESET on the Arduino to run the test again."));
}

void loop() { }
