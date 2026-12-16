/*
  motor_test.ino  -  MANUAL wheel rotation test (Arduino Mega + 2x BTS7960 + 2 encoders)

  Same wiring as rover_base.ino:
    LEFT  BTS7960: RPWM 5,  LPWM 6,  R_EN + L_EN -> 22
    RIGHT BTS7960: RPWM 9,  LPWM 10, R_EN + L_EN -> 23
    left-front  encoder: CHANNEL A -> 2,  CHANNEL B -> 3
    right-front encoder: CHANNEL A -> 18, CHANNEL B -> 19

  !! Put the rover on a box so the wheels are IN THE AIR for the first tests !!

  Serial Monitor: 115200 baud, line ending "Newline". Type a command + Enter:

    l 100      LEFT side runs with power 100   (-255 .. 255, minus = backward)
    r 100      RIGHT side runs with power 100
    b 100      BOTH sides run with power 100
    s          STOP

    t 1        BOTH wheels turn exactly 1 rotation forward   (t -2 = 2 rotations backward)
    tl 1       only LEFT wheel  1 rotation   (tl 0.5 = half a turn)
    tr 1       only RIGHT wheel 1 rotation

    z          reset encoder counts to 0
    p 120      set the power used by the t / tl / tr commands (default 100)
    ?          show this help

  Safety: motors stop automatically after RUN_TIMEOUT_MS (10 s) of running.
  While running, counts are printed every 0.25 s.
*/

// ---------------- pins ----------------
const uint8_t L_RPWM = 5,  L_LPWM = 6,  L_EN = 22;
const uint8_t R_RPWM = 9,  R_LPWM = 10, R_EN = 23;
const uint8_t ENC_L_A = 2,  ENC_L_B = 3;
const uint8_t ENC_R_A = 18, ENC_R_B = 19;

// ---------------- settings ----------------
// Keep these the SAME as in rover_base.ino. If a test shows a wrong direction,
// change it here AND in rover_base.ino.
const bool INVERT_LEFT_MOTOR    = false;
const bool INVERT_RIGHT_MOTOR   = true;
const bool INVERT_LEFT_ENCODER  = false;
const bool INVERT_RIGHT_ENCODER = true;

const float COUNTS_PER_WHEEL_REV = 2500.8;    // 48 x 52.1 (measured: L 2524, R 2424)
const unsigned long RUN_TIMEOUT_MS = 10000;   // safety stop
const int SLOW_PWM = 60;                      // used for the last part of a "t" move

// ---------------- encoders ----------------
volatile long ticksL = 0, ticksR = 0;
volatile uint8_t stateL = 0, stateR = 0;
const int8_t QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

void isrLeft() {
  uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  ticksL += QDEC[(stateL << 2) | s]; stateL = s;
}
void isrRight() {
  uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  ticksR += QDEC[(stateR << 2) | s]; stateR = s;
}
long countL() { noInterrupts(); long t = ticksL; interrupts(); return INVERT_LEFT_ENCODER ? -t : t; }
long countR() { noInterrupts(); long t = ticksR; interrupts(); return INVERT_RIGHT_ENCODER ? -t : t; }

// ---------------- motors ----------------
void setMotor(uint8_t rpwm, uint8_t lpwm, int power, bool invert) {
  power = constrain(power, -255, 255);
  if (invert) power = -power;
  if (power >= 0) { analogWrite(lpwm, 0); analogWrite(rpwm, power); }
  else            { analogWrite(rpwm, 0); analogWrite(lpwm, -power); }
}
int powerL = 0, powerR = 0;
void setLeft(int p)  { powerL = p; setMotor(L_RPWM, L_LPWM, p, INVERT_LEFT_MOTOR); }
void setRight(int p) { powerR = p; setMotor(R_RPWM, R_LPWM, p, INVERT_RIGHT_MOTOR); }

// ---------------- state ----------------
bool running = false;
unsigned long runStart = 0, lastPrint = 0;
int turnPower = 100;

// "turn N rotations" mode
bool turnL = false, turnR = false;
long startL = 0, startR = 0, goalTicks = 0;   // goalTicks signed
int  turnDir = 1;

void printCounts() {
  long l = countL(), r = countR();
  Serial.print(F("LEFT: "));  Serial.print(l);
  Serial.print(F(" ticks ("));  Serial.print(l / COUNTS_PER_WHEEL_REV, 2);
  Serial.print(F(" turns)  power ")); Serial.print(powerL);
  Serial.print(F("   |   RIGHT: ")); Serial.print(r);
  Serial.print(F(" ticks ("));  Serial.print(r / COUNTS_PER_WHEEL_REV, 2);
  Serial.print(F(" turns)  power ")); Serial.println(powerR);
}

void stopAll(const __FlashStringHelper *why) {
  setLeft(0); setRight(0);
  running = turnL = turnR = false;
  Serial.print(F(">> STOP ")); Serial.println(why);
  printCounts();
}

void help() {
  Serial.println(F("\n=== MOTOR TEST (wheels in the air!) ==="));
  Serial.println(F(" l 100 | r 100 | b 100   run left / right / both  (-255..255)"));
  Serial.println(F(" t 1 | tl 1 | tr 1       turn both / left / right exactly N rotations"));
  Serial.println(F(" s                       stop"));
  Serial.println(F(" z                       reset counts"));
  Serial.println(F(" p 120                   power used by t/tl/tr"));
  Serial.println(F(" ?                       help\n"));
}

void startRun() { running = true; runStart = millis(); lastPrint = 0; }

void startTurn(bool left, bool right, float rotations) {
  if (rotations == 0) { Serial.println(F("give a number of rotations, e.g. t 1")); return; }
  turnDir = rotations > 0 ? 1 : -1;
  goalTicks = (long)(fabs(rotations) * COUNTS_PER_WHEEL_REV);
  startL = countL(); startR = countR();
  turnL = left; turnR = right;
  if (left)  setLeft(turnDir * turnPower);  else setLeft(0);
  if (right) setRight(turnDir * turnPower); else setRight(0);
  Serial.print(F(">> turning ")); Serial.print(rotations, 2);
  Serial.print(F(" rotation(s) = ")); Serial.print(goalTicks); Serial.println(F(" ticks"));
  startRun();
}

// returns true when this wheel has reached its goal
bool updateTurnWheel(bool left) {
  long done = (left ? countL() - startL : countR() - startR) * turnDir;  // progress in the wanted direction
  long remaining = goalTicks - done;
  if (remaining <= 0) { if (left) setLeft(0); else setRight(0); return true; }
  int p = (remaining < COUNTS_PER_WHEEL_REV * 0.1) ? SLOW_PWM : turnPower;  // slow down for last 10 %
  if (left) setLeft(turnDir * p); else setRight(turnDir * p);
  return false;
}

// ---------------- commands ----------------
char buf[32]; uint8_t len = 0;
unsigned long lastCharTime = 0;

void handle(char *line) {
  while (*line == ' ') line++;
  if (*line == 0) return;
  Serial.print(F("<< received: ")); Serial.println(line);
  char c1 = tolower(line[0]);
  char c2 = tolower(line[1]);
  if (c1 == 't' && (c2 == 'l' || c2 == 'r')) {
    float n = atof(line + 2);
    startTurn(c2 == 'l', c2 == 'r', n);
    return;
  }
  float v = atof(line + 1);
  switch (c1) {
    case 'l': setLeft((int)v);  turnL = turnR = false; startRun(); Serial.print(F(">> LEFT power "));  Serial.println((int)v); break;
    case 'r': setRight((int)v); turnL = turnR = false; startRun(); Serial.print(F(">> RIGHT power ")); Serial.println((int)v); break;
    case 'b': setLeft((int)v); setRight((int)v); turnL = turnR = false; startRun();
              Serial.print(F(">> BOTH power ")); Serial.println((int)v); break;
    case 't': startTurn(true, true, v); break;
    case 's': stopAll(F("(command)")); break;
    case 'z': noInterrupts(); ticksL = ticksR = 0; interrupts();
              Serial.println(F(">> counts reset to 0")); printCounts(); break;
    case 'p': turnPower = constrain((int)v, 30, 255);
              Serial.print(F(">> turn power = ")); Serial.println(turnPower); break;
    case '?': help(); break;
    default:  Serial.print(F("unknown command: ")); Serial.println(line); help();
  }
  if (running && powerL == 0 && powerR == 0 && !turnL && !turnR) running = false;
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
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    lastCharTime = millis();
    if (ch == '\r' || ch == '\n') {         // works with any line-ending setting
      if (len > 0) { buf[len] = 0; handle(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) buf[len++] = ch;
  }
  if (len > 0 && millis() - lastCharTime > 100) { buf[len] = 0; handle(buf); len = 0; }

  if (turnL || turnR) {
    bool doneL = !turnL || updateTurnWheel(true);
    bool doneR = !turnR || updateTurnWheel(false);
    if (doneL && doneR) { delay(300); stopAll(F("(rotation done)")); }
  }

  if (running) {
    if (millis() - runStart > RUN_TIMEOUT_MS) stopAll(F("(10 s safety timeout)"));
    else if (millis() - lastPrint >= 250) { lastPrint = millis(); printCounts(); }
  }
}
