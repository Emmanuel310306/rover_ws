/*
  rover_base.ino  -  Arduino Mega 2560 firmware for the excavation rover

  Hardware
    * 2x BTS7960 motor drivers
        - LEFT  driver -> left-front + left-back motors (wired in parallel)
        - RIGHT driver -> right-front + right-back motors (wired in parallel)
    * 2x SCX3530 hall encoders (on the LEFT-FRONT and RIGHT-FRONT motors)
    * (later) 3rd BTS7960 for the linear actuator  -> pins reserved below

  Serial (USB, 115200 baud). Every line ends with '\n'.
    Laptop -> Arduino
      V <left> <right>    target wheel speed in encoder ticks / second  (closed loop, PID)
      P <left> <right>    raw motor power  -255 .. 255                   (open loop, for testing)
      S                   stop motors
      R                   reset encoder counts to 0
    Arduino -> laptop (50 times per second)
      E <left_ticks> <right_ticks> <millis>

  Safety: if no V/P command arrives for 0.5 s the motors stop.

  You can test everything from the Arduino IDE Serial Monitor (115200 baud, "Newline"):
      type   P 80 80    -> both sides turn slowly forward
      type   S          -> stop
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

// (reserved for the linear-actuator BTS7960 - next step)
// const uint8_t A_RPWM = 44, A_LPWM = 45, A_EN = 24;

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

// ===================== MOTOR / CONTROL SETTINGS =====================
const float MAX_TICKS_PER_SEC = 3918.0;   // 94 rpm * 2500.8 ticks/rev / 60  (no-load top speed)
const float KP = 0.03;                    // PID gains (power per tick/s of error)
const float KI = 0.06;
const int   MIN_PWM = 25;                 // below this the motors only hum
const unsigned long CONTROL_PERIOD_MS = 20;   // 50 Hz
const unsigned long CMD_TIMEOUT_MS    = 500;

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

void stopAll() {
  mode = MODE_STOP; targetL = targetR = 0; integL = integR = 0;
  setLeft(0); setRight(0);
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

  Serial.println(F("# rover_base ready. Commands: V l r | P l r | S | R"));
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

    Serial.print('E'); Serial.print(' ');
    Serial.print(tL); Serial.print(' ');
    Serial.print(tR); Serial.print(' ');
    Serial.println(now);
  }
}
