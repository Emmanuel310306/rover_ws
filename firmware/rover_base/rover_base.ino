/*
  rover_base.ino  -  Arduino Mega 2560 firmware for the excavation rover

  Hardware
    * 2x BTS7960 motor drivers
        - LEFT  driver -> left-front + left-back motors (wired in parallel)
        - RIGHT driver -> right-front + right-back motors (wired in parallel)
    * 2x SCX3530 hall encoders (on the LEFT-FRONT and RIGHT-FRONT motors)
    * SmartElex 15D motor driver (channel 1) for the LINEAR ACTUATOR (dig / dump)
        DIP switches: 1=OFF(0) 2=OFF(0) 3=ON(1) 4=OFF(0)  = PWM, independent, linear
        full extend 25 s, full retract 25 s (no position sensor: position is estimated by time)

  Serial (USB, 115200 baud). Every line ends with '\n'.
    Laptop -> Arduino
      V <left> <right>    target wheel speed in encoder ticks / second  (closed loop, PID)
      P <left> <right>    raw motor power  -255 .. 255                   (open loop, for testing)
      S                   stop motors AND actuator
      R                   reset encoder counts to 0
      A E                 actuator: fully EXTEND   (dig)     25 s (+ a little extra to reach the end)
      A R                 actuator: fully RETRACT  (dump)    25 s (+ a little extra)
      A H                 actuator: HOME = retract fully, then position = 0 % (do this at start)
      A S                 actuator: stop
      A <0..100>          actuator: go to that % of the stroke (estimated by time)
    Arduino -> laptop
      E <left_ticks> <right_ticks> <millis>      50 times per second
      A <position %> <moving: 1 extend, -1 retract, 0 stopped>    5 times per second

  Safety: if no V/P command arrives for 0.5 s the motors stop.

  You can test everything from the Arduino IDE Serial Monitor (115200 baud, "Newline"):
      type   P 80 80    -> both sides turn slowly forward
      type   S          -> stop
      type   A E        -> actuator extends (watch the "A <pos> 1" lines count up to 100)
      type   A R        -> actuator retracts
  The actuator position is ESTIMATED from time; at power-on / USB connect it is assumed 0 %
  (fully retracted). The mission sends "A H" (home) at its start to make that true.
*/

// ===================== PIN MAP (Arduino Mega) =====================
// Encoders: must be on interrupt pins (Mega: 2, 3, 18, 19, 20, 21)
// (encoder OUT1/OUT2 are MOTOR power -> BTS7960 M+/M-, never to the Arduino)
const uint8_t ENC_L_A = 2;    // left-front encoder CHANNEL A pin
const uint8_t ENC_L_B = 3;    // left-front encoder CHANNEL B pin
const uint8_t ENC_R_A = 18;   // right-front encoder CHANNEL A pin
const uint8_t ENC_R_B = 19;   // right-front encoder CHANNEL B pin

// LEFT BTS7960
const uint8_t L_RPWM = 5;     // PWM
const uint8_t L_LPWM = 6;     // PWM
const uint8_t L_EN   = 22;    // connect to BOTH R_EN and L_EN of the left driver

// RIGHT BTS7960
const uint8_t R_RPWM = 9;     // PWM
const uint8_t R_LPWM = 10;    // PWM
const uint8_t R_EN   = 23;    // connect to BOTH R_EN and L_EN of the right driver

// LINEAR ACTUATOR - SmartElex 15D, channel 1 (Independent PWM mode, DIP 1=0 2=0 3=1 4=0)
const uint8_t ACT_PWM = 44;   // -> 15D "PWM1": speed  (PWM pin)
const uint8_t ACT_DIR = 24;   // -> 15D "DIR1": direction (HIGH / LOW).  15D "GND" -> Mega GND
                              // (15D header: GND, PWM2, DIR2, PWM1, DIR1 - PWM2/DIR2 unused)

// ===================== DIRECTION FIXES =====================
// Set these after the "direction test" in the guide (true/false).
// Goal: "P 80 80" makes the rover drive FORWARD and BOTH encoder counts go UP.
// 16-Dec: found with direction_test.ino on the real rover - this combination works:
//   P/teleop forward -> all wheels forward, both encoder counts go UP.
// Check again if wiring changes: turn a wheel FORWARD by hand -> its count must go UP.
const bool INVERT_LEFT_MOTOR    = false;
const bool INVERT_RIGHT_MOTOR   = false;
const bool INVERT_LEFT_ENCODER  = false;
const bool INVERT_RIGHT_ENCODER = true;
// Actuator: "A E" must EXTEND. If it retracts instead -> set true (or swap M1A / M1B wires).
const bool INVERT_ACTUATOR      = false;

// ===================== MOTOR / CONTROL SETTINGS =====================
const float MAX_TICKS_PER_SEC = 3918.0;   // 94 rpm * 2500.8 ticks/rev / 60  (no-load top speed)
const float KP = 0.03;                    // PID gains (power per tick/s of error)
const float KI = 0.06;
const int   MIN_PWM = 25;                 // below this the motors only hum
const unsigned long CONTROL_PERIOD_MS = 20;   // 50 Hz
const unsigned long CMD_TIMEOUT_MS    = 500;

// ===================== LINEAR ACTUATOR SETTINGS =====================
const unsigned long ACT_EXTEND_MS  = 25000;   // full stroke OUT  (measured: 25 s)   <-- TUNE
const unsigned long ACT_RETRACT_MS = 25000;   // full stroke IN   (measured: 25 s)   <-- TUNE
const unsigned long ACT_EXTRA_MS   = 2000;    // keep pushing a bit at 0 % / 100 % so it really
                                              // reaches the end (its own limit switch stops it)
const int ACT_POWER = 235;                    // 0-255 PWM duty = 92 % -> ~full speed on the 15D
                                              // (15D: < 8 % = stop, 8-94 % = speed). Not 255: a
                                              // constant HIGH has no pulses for the 15D to measure

// ===================== ENCODERS (x4 quadrature) =====================
volatile long ticksL = 0, ticksR = 0;
volatile uint8_t stateL = 0, stateR = 0;
// table[old_state<<2 | new_state] = -1, 0, +1
const int8_t QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

void isrLeft() {
  uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  ticksL += QDEC[(stateL << 2) | s];
  stateL = s;
}
void isrRight() {
  uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  ticksR += QDEC[(stateR << 2) | s];
  stateR = s;
}

long readTicks(bool left) {
  noInterrupts();
  long t = left ? ticksL : ticksR;
  interrupts();
  if (left)  return INVERT_LEFT_ENCODER  ? -t : t;
  else       return INVERT_RIGHT_ENCODER ? -t : t;
}

// ===================== MOTORS =====================
void setMotor(uint8_t rpwm, uint8_t lpwm, int power, bool invert) {
  power = constrain(power, -255, 255);
  if (invert) power = -power;
  if (power >= 0) { analogWrite(lpwm, 0); analogWrite(rpwm, power); }
  else            { analogWrite(rpwm, 0); analogWrite(lpwm, -power); }
}
void setLeft(int p)  { setMotor(L_RPWM, L_LPWM, p, INVERT_LEFT_MOTOR); }
void setRight(int p) { setMotor(R_RPWM, R_LPWM, p, INVERT_RIGHT_MOTOR); }

// ===================== CONTROL STATE =====================
enum Mode { MODE_STOP, MODE_PWM, MODE_VEL };
Mode mode = MODE_STOP;
float targetL = 0, targetR = 0;     // ticks/s (VEL) or power (PWM)
float integL = 0, integR = 0;
long  lastTicksL = 0, lastTicksR = 0;
unsigned long lastControl = 0, lastCmd = 0;

int pidStep(float target, float measured, float &integ, float dt) {
  if (fabs(target) < 1.0) { integ = 0; return 0; }
  float err = target - measured;
  integ += err * dt;
  // allow the I-term to reach FULL power: a skid-steer turn on the floor needs much more
  // torque than driving straight (wheels must slide sideways) - the PI keeps pushing until it turns
  integ = constrain(integ, -255.0 / KI, 255.0 / KI);
  float out = target / MAX_TICKS_PER_SEC * 255.0 + KP * err + KI * integ;
  if (fabs(out) < MIN_PWM) out = (out > 0 ? MIN_PWM : -MIN_PWM);
  return (int)constrain(out, -255.0, 255.0);
}

// ===================== LINEAR ACTUATOR =====================
float actPos = 0.0;            // estimated position 0 = fully retracted, 1 = fully extended
float actTarget = 0.0;         // where it should go
int8_t actDir = 0;             // +1 extending, -1 retracting, 0 stopped
bool actToEnd = false;         // target is an end (0 / 1): add ACT_EXTRA_MS
unsigned long actExtraUntil = 0;
unsigned long lastActReport = 0;

void actOutput(int8_t dir) {           // drive the 15D channel 1
  actDir = dir;
  bool extend = (dir > 0) != INVERT_ACTUATOR;
  digitalWrite(ACT_DIR, extend ? HIGH : LOW);
  analogWrite(ACT_PWM, dir == 0 ? 0 : ACT_POWER);
}
void actStop() { actOutput(0); actExtraUntil = 0; actTarget = actPos; }

void actGoTo(float target, bool toEnd) {
  actTarget = constrain(target, 0.0, 1.0);
  actToEnd = toEnd;
  actExtraUntil = 0;
  if (toEnd)                      actOutput(actTarget > 0.5 ? 1 : -1);   // always run to the end
  else if (actTarget > actPos)    actOutput(1);
  else if (actTarget < actPos)    actOutput(-1);
  else                            actOutput(0);
}

void actUpdate(float dt, unsigned long now) {
  if (actDir == 0) return;
  // estimated position from time
  actPos += actDir * dt * 1000.0 / (actDir > 0 ? ACT_EXTEND_MS : ACT_RETRACT_MS);
  bool reached = (actDir > 0) ? (actPos >= actTarget) : (actPos <= actTarget);
  if (!reached) return;
  actPos = constrain(actPos, 0.0, 1.0);
  if (actToEnd) {                                  // at 0 % / 100 %: push ACT_EXTRA_MS more
    if (actExtraUntil == 0) actExtraUntil = now + ACT_EXTRA_MS;
    if ((long)(now - actExtraUntil) < 0) return;
    actPos = actTarget;                            // now surely at the end
  }
  actOutput(0);
}

void stopAll() {
  mode = MODE_STOP; targetL = targetR = 0; integL = integR = 0;
  setLeft(0); setRight(0);
  actStop();
}

// ===================== SERIAL COMMANDS =====================
char buf[48]; uint8_t len = 0;

void handleLine(char *line) {
  char c = toupper(line[0]);
  if (c == 'V' || c == 'P') {
    float a = 0, b = 0;
    char *p = line + 1;
    a = strtod(p, &p);
    b = strtod(p, &p);
    targetL = a; targetR = b;
    if (c == 'V') { if (mode != MODE_VEL) { integL = integR = 0; } mode = MODE_VEL; }
    else          { mode = MODE_PWM; }
    lastCmd = millis();
  } else if (c == 'S') {
    stopAll();
  } else if (c == 'R') {
    noInterrupts(); ticksL = ticksR = 0; interrupts();
    lastTicksL = lastTicksR = 0;
  } else if (c == 'A') {                       // linear actuator
    char *p = line + 1;
    while (*p == ' ') p++;
    char a = toupper(*p);
    if (a == 'E')      actGoTo(1.0, true);
    else if (a == 'R') actGoTo(0.0, true);
    else if (a == 'H') { actPos = 1.0; actGoTo(0.0, true); }   // assume worst case: full retract
    else if (a == 'S') actStop();
    else if ((a >= '0' && a <= '9') || a == '.') {
      float pct = strtod(p, NULL);
      actGoTo(pct / 100.0, pct <= 0.0 || pct >= 100.0);
    }
    lastActReport = 0;                         // report the new state right away
  }
}

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len > 0) { buf[len] = 0; handleLine(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT); pinMode(L_EN, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT); pinMode(R_EN, OUTPUT);
  pinMode(ACT_PWM, OUTPUT); pinMode(ACT_DIR, OUTPUT);
  stopAll();
  digitalWrite(L_EN, HIGH);   // enable both drivers
  digitalWrite(R_EN, HIGH);

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  stateL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  stateR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrRight, CHANGE);

  Serial.println(F("# rover_base ready. Commands: V l r | P l r | S | R | A E/R/H/S/<0-100>"));
  lastControl = millis();
}

void loop() {
  readSerial();
  unsigned long now = millis();

  // safety: stop if the laptop stops talking
  if (mode != MODE_STOP && now - lastCmd > CMD_TIMEOUT_MS) stopAll();

  if (now - lastControl >= CONTROL_PERIOD_MS) {
    float dt = (now - lastControl) / 1000.0;
    lastControl = now;
    long tL = readTicks(true), tR = readTicks(false);
    float speedL = (tL - lastTicksL) / dt;   // ticks per second
    float speedR = (tR - lastTicksR) / dt;
    lastTicksL = tL; lastTicksR = tR;

    if (mode == MODE_VEL) {
      setLeft(pidStep(targetL, speedL, integL, dt));
      setRight(pidStep(targetR, speedR, integR, dt));
    } else if (mode == MODE_PWM) {
      setLeft((int)targetL);
      setRight((int)targetR);
    }

    actUpdate(dt, now);

    Serial.print('E'); Serial.print(' ');
    Serial.print(tL); Serial.print(' ');
    Serial.print(tR); Serial.print(' ');
    Serial.println(now);
  }

  if (lastActReport == 0 || now - lastActReport >= 200) {     // actuator state, 5 Hz
    lastActReport = now;
    Serial.print('A'); Serial.print(' ');
    Serial.print((int)(actPos * 100.0 + 0.5)); Serial.print(' ');
    Serial.println(actDir);
  }
}
