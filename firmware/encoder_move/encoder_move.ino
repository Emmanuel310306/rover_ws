/*
  encoder_move.ino  -  type an ENCODER VALUE (counts), the wheel turns exactly that much and stops

  Serial Monitor: 115200 baud (any line ending). Type + Enter:

     2500       BOTH wheels move 2500 encoder counts forward
     -1250      BOTH wheels move 1250 counts backward
     l 2500     only LEFT wheel  2500 counts
     r -2500    only RIGHT wheel 2500 counts backward
     t 1        BOTH wheels: 1 full ROTATION (uses ..._COUNTS_PER_ROTATION below)
     z          reset counts to 0
     s          stop
     v 200      change speed now (40..255)
     ?          help

  Wiring:
    LEFT  BTS7960: RPWM 5, LPWM 6,  R_EN + L_EN -> 22, VCC 5V, GND GND
    RIGHT BTS7960: RPWM 9, LPWM 10, R_EN + L_EN -> 23, VCC 5V, GND GND
    left-front  encoder: CHANNEL A -> 2,  CHANNEL B -> 3,  VCC 5V, GND
    right-front encoder: CHANNEL A -> 18, CHANNEL B -> 19, VCC 5V, GND
*/

// =====================================================================
// ===================  SETTINGS  -  CHANGE ONLY THESE  =================
// =====================================================================

// Encoder counts for ONE full wheel rotation (only used by the "t" command and the
// "rot" numbers on screen; typed values like 2500 are always raw encoder counts)
const float LEFT_COUNTS_PER_ROTATION  = 2500;   // your test: 2524
const float RIGHT_COUNTS_PER_ROTATION = 2500;   // your test: 2424

// Reverse the rotation direction of a wheel
//   false = normal
//   true  = the wheel turns the OTHER way
const bool REVERSE_LEFT  = false;
const bool REVERSE_RIGHT = false;

// Speed of the motors (40 = slow ... 255 = full speed)
const int SPEED = 150;

// =====================================================================
// ===============  (you normally do not need to change below)  ========
// =====================================================================

// Wheel type first (before any function) so the Arduino IDE can use it.
struct Wheel {
  const char *name;
  bool active;
  long start;
  long target;
  unsigned long inTolSince;
};
Wheel WL = {"LEFT", false, 0, 0, 0};
Wheel WR = {"RIGHT", false, 0, 0, 0};

// ---------------- pins ----------------
const uint8_t L_RPWM = 5,  L_LPWM = 6,  L_EN = 22;
const uint8_t R_RPWM = 9,  R_LPWM = 10, R_EN = 23;
const uint8_t ENC_L_A = 2,  ENC_L_B = 3;
const uint8_t ENC_R_A = 18, ENC_R_B = 19;

// ---------------- wiring direction (already tested, keep as is) ----------------
// These match how the motors/encoders are wired. Only change one if the program
// prints "motor and encoder disagree".
const bool LEFT_MOTOR_FLIP    = false;
const bool RIGHT_MOTOR_FLIP   = true;
const bool LEFT_ENCODER_FLIP  = false;
const bool RIGHT_ENCODER_FLIP = true;

// REVERSE_xxx flips motor AND encoder together, so the control keeps working
const bool INVERT_LEFT_MOTOR    = LEFT_MOTOR_FLIP    != REVERSE_LEFT;
const bool INVERT_RIGHT_MOTOR   = RIGHT_MOTOR_FLIP   != REVERSE_RIGHT;
const bool INVERT_LEFT_ENCODER  = LEFT_ENCODER_FLIP  != REVERSE_LEFT;
const bool INVERT_RIGHT_ENCODER = RIGHT_ENCODER_FLIP != REVERSE_RIGHT;

// ---------------- control tuning ----------------
int   maxPower  = SPEED;
const int   MIN_POWER = 45;   // smallest power that still turns the wheel (raise if it hums near target)
const float KP        = 0.25; // power per count of error (bigger = brakes later, may overshoot)
const long  TOLERANCE = 15;   // counts; "close enough"
const unsigned long MOVE_TIMEOUT_MS = 20000;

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

// ---------------- control ----------------
unsigned long moveStart = 0, lastPrint = 0;
bool aborted = false;

int powerFor(long error) {
  if (labs(error) <= TOLERANCE) return 0;
  float p = KP * labs(error);
  p = constrain(p, (float)MIN_POWER, (float)maxPower);
  return error > 0 ? (int)p : -(int)p;
}

// returns true when this wheel is finished
bool updateWheel(Wheel &w, long count, void (*setPower)(int)) {
  if (!w.active) return true;
  long error = w.target - count;
  int p = powerFor(error);
  setPower(p);

  // safety: after 0.4 s the wheel must move TOWARDS the target
  long moved = count - w.start;
  long wanted = w.target - w.start;
  if (millis() - moveStart > 400 && labs(moved) > 60 && (moved > 0) != (wanted > 0)) {
    setLeft(0); setRight(0);
    WL.active = WR.active = false;
    aborted = true;
    Serial.print(F("\n!! ")); Serial.print(w.name);
    Serial.println(F(" wheel: motor and encoder disagree (count goes the WRONG way)."));
    Serial.print(F("!! Change ")); Serial.print(w.name);
    Serial.println(F("_ENCODER_FLIP (true <-> false), upload again."));
    return true;
  }

  if (p == 0) {
    if (w.inTolSince == 0) w.inTolSince = millis();
    if (millis() - w.inTolSince > 250) { w.active = false; return true; }   // settled
  } else {
    w.inTolSince = 0;
  }
  return false;
}

void printStatus() {
  long l = countL(), r = countR();
  Serial.print(F("LEFT ")); Serial.print(l); Serial.print(F(" (")); Serial.print(l / LEFT_COUNTS_PER_ROTATION, 2); Serial.print(F(" rot)"));
  if (WL.active) { Serial.print(F(" -> ")); Serial.print(WL.target); }
  Serial.print(F("   |   RIGHT ")); Serial.print(r); Serial.print(F(" (")); Serial.print(r / RIGHT_COUNTS_PER_ROTATION, 2); Serial.print(F(" rot)"));
  if (WR.active) { Serial.print(F(" -> ")); Serial.print(WR.target); }
  Serial.println();
}

// amount = wheel rotations (useCounts = false) or raw encoder counts (useCounts = true)
void startMove(bool left, bool right, float amount, bool useCounts) {
  long dl = useCounts ? (long)amount : (long)(amount * LEFT_COUNTS_PER_ROTATION);
  long dr = useCounts ? (long)amount : (long)(amount * RIGHT_COUNTS_PER_ROTATION);
  long l = countL(), r = countR();
  WL.active = left;  WL.start = l; WL.target = l + dl; WL.inTolSince = 0;
  WR.active = right; WR.start = r; WR.target = r + dr; WR.inTolSince = 0;
  moveStart = millis();
  aborted = false;
  Serial.print(F(">> MOVE ")); Serial.print(left && right ? F("BOTH") : (left ? F("LEFT") : F("RIGHT")));
  if (useCounts) { Serial.print(F(" by ")); Serial.print((long)amount); Serial.println(F(" counts")); }
  else {
    Serial.print(F(" by ")); Serial.print(amount, 2); Serial.print(F(" rotation(s) = "));
    if (left)  { Serial.print(dl); Serial.print(F(" counts left  ")); }
    if (right) { Serial.print(dr); Serial.print(F(" counts right")); }
    Serial.println();
  }
}

void stopAll() { setLeft(0); setRight(0); WL.active = WR.active = false; }

void help() {
  Serial.println(F("\n=== ENCODER MOVE ==="));
  Serial.println(F(" 2500       both wheels move 2500 encoder counts forward"));
  Serial.println(F(" -1250      both wheels move 1250 counts backward"));
  Serial.println(F(" l 2500     left only        r -2500   right only (backward)"));
  Serial.println(F(" t 1        both wheels 1 full rotation (t 0.5 = half)"));
  Serial.println(F(" z reset | s stop | v 200 speed | ? help"));
  Serial.print  (F(" counts per rotation: left ")); Serial.print(LEFT_COUNTS_PER_ROTATION, 0);
  Serial.print  (F(", right ")); Serial.println(RIGHT_COUNTS_PER_ROTATION, 0);
  Serial.println();
}

// ---------------- serial input ----------------
char buf[32]; uint8_t len = 0;
unsigned long lastCharTime = 0;

void handle(char *line) {
  while (*line == ' ') line++;
  if (*line == 0) return;
  Serial.print(F("<< received: ")); Serial.println(line);
  char c = tolower(line[0]);
  if (isdigit(c) || c == '-' || c == '+' || c == '.') { startMove(true, true, atof(line), true); return; }  // counts
  float v = atof(line + 1);
  switch (c) {
    case 'l': startMove(true, false, v, true); break;    // counts
    case 'r': startMove(false, true, v, true); break;    // counts
    case 't': startMove(true, true, v, false); break;    // rotations
    case 'z': stopAll(); noInterrupts(); ticksL = ticksR = 0; interrupts();
              Serial.println(F(">> counts reset to 0")); printStatus(); break;
    case 's': stopAll(); Serial.println(F(">> STOP")); printStatus(); break;
    case 'v': maxPower = constrain((int)v, 40, 255);
              Serial.print(F(">> speed = ")); Serial.println(maxPower); break;
    case '?': help(); break;
    default:  Serial.print(F("unknown: ")); Serial.println(line); help();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT); pinMode(L_EN, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT); pinMode(R_EN, OUTPUT);
  setLeft(0); setRight(0);
  digitalWrite(L_EN, HIGH); digitalWrite(R_EN, HIGH);

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  stateL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  stateR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrRight, CHANGE);
  help();
  printStatus();
}

void loop() {
  // works with ANY Serial Monitor line-ending setting
  while (Serial.available()) {
    char ch = Serial.read();
    lastCharTime = millis();
    if (ch == '\r' || ch == '\n') {
      if (len > 0) { buf[len] = 0; handle(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) buf[len++] = ch;
  }
  if (len > 0 && millis() - lastCharTime > 100) { buf[len] = 0; handle(buf); len = 0; }

  if (WL.active || WR.active) {
    bool dL = updateWheel(WL, countL(), setLeft);
    bool dR = updateWheel(WR, countR(), setRight);
    if (millis() - lastPrint > 250) { lastPrint = millis(); printStatus(); }
    if (dL && dR) {
      stopAll();
      delay(200);
      Serial.println(aborted ? F(">> STOPPED (fix the setting, upload again)") : F(">> DONE"));
      printStatus();
    } else if (millis() - moveStart > MOVE_TIMEOUT_MS) {
      stopAll();
      Serial.println(F(">> STOP: timeout (wheel blocked or speed too low? try  v 200 )"));
      printStatus();
    }
  }
}
