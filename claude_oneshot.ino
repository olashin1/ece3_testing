#include <ECE3.h>

// ===== PINS =====
const int LEFT_PWM = 40, RIGHT_PWM = 39, LEFT_DIR = 29, RIGHT_DIR = 30, MOTOR_NSLP = 31;

// ===== SENSORS =====
const int N = 8;
const int WEIGHTS[N] = {-2500, -1800, -1100, -400, 400, 1100, 1800, 2500};
const uint16_t LINE_THRESHOLD = 1500;   // Filtered reading above this = black.
const int MAX_ERROR = 2500;             // Outermost sensor weight.
const unsigned long LOOP_US = 5000;     // Fixed 5 ms loop, so KD acts the same every loop.

// ===== SPEED =====
const int BASE_SPEED = 140;             // Straight-line speed. Raise in steps of 10.
const int CURVE_SPEED = 60;             // Speed when the line is at the outermost sensor.
const float ACCEL = 2.5;                // Max speed gain per loop. Slowing is instant, speeding up is
                                        // gradual, so it doesn't surge between back-to-back curves.

// ===== STEERING =====
// Steering is a FRACTION of forward speed: the turn radius for a given error is the same at any
// speed, so raising BASE_SPEED no longer makes it run wide. turn = 1.0 means the inside wheel stops.
const float KP = 0.00045;               // Error 2500 -> turn 1.1.
const float KD = 0.005;                 // Raise if it weaves on straights, lower if it buzzes.
const float MAX_TURN = 1.35;            // Above 1 the inside wheel reverses slightly in tight curves.

// ===== PIVOT (zero-radius turn) =====
const int SHARP_ERROR = 2200;           // Line only on the outermost sensor -> pivot. Lower = pivot more.
const int CONFIRM = 2;                  // Readings in a row before a pivot or a bar is believed.
const int PIVOT_SPEED = 130;
const int PIVOT_EXIT = 1100;            // Stop pivoting this far before center; momentum finishes it.
                                        // Lower if it stops short, raise if it overshoots.
const int SWEEP_COUNTS = 200;           // ~110 deg. No line by then -> sweep back the other way.

// ===== 180 TURN AND STOP =====
const int TURN_SPEED = 220;             // Fast, blind part of the 180.
const int TURN_BLIND_COUNTS = 220;      // ~125 deg spun ignoring sensors (320 counts ~ 180 deg).
const int TURN_MAX_COUNTS = 480;        // Stop looking for the line after ~270 deg.
const int BAR_IGNORE_COUNTS = 150;      // Ignore bars this close to the start or the 180.

// ===== STATE =====
enum State { FOLLOW, PIVOT, TURN180, DONE };
State state = FOLLOW;
uint16_t raw[N], hist[3][N], s[N];      // s[] = median of the last 3 readings (kills single glitches).
int histIdx = 0;
bool primed = false, turnedAround = false;
int lastPos = 0, prevError = 0, lastSide = 1, dir = 1, sweepLimit = SWEEP_COUNTS;
int lostCount = 0, sharpCount = 0, barCount = 0;
long markL, markR, odoL, odoR;          // Encoder snapshots: current turn / distance since start or 180.
float speed = CURVE_SPEED;              // Start already rolling, then ramp up to BASE_SPEED.

// ===== MOTORS (positive = forward) =====
void setMotor(int pwmPin, int dirPin, int v) {
  v = constrain(v, -255, 255);
  digitalWrite(dirPin, v < 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(v));
}
void drive(float l, float r) {
  float m = max(abs(l), abs(r));
  if (m > 255) { l = l * 255 / m; r = r * 255 / m; }   // Scale both, so the turn ratio is kept.
  setMotor(LEFT_PWM, LEFT_DIR, (int)l);
  setMotor(RIGHT_PWM, RIGHT_DIR, (int)r);
}
void spin(int d, int sp) { drive(-d * sp, d * sp); }   // d = +1 spins toward +error, -1 the other way.

// ===== ENCODERS =====
void setMark(long &l, long &r) { l = getEncoderCount_left(); r = getEncoderCount_right(); }
int since(long l, long r) {
  return (abs(getEncoderCount_left() - l) + abs(getEncoderCount_right() - r)) / 2;
}

// ===== SENSORS =====
uint16_t med3(uint16_t a, uint16_t b, uint16_t c) { return max(min(a, b), min(max(a, b), c)); }

void readSensors() {
  ECE3_read_IR(raw);
  for (int i = 0; i < N; i++) {
    if (!primed) hist[0][i] = hist[1][i] = hist[2][i] = raw[i];
    else hist[histIdx][i] = raw[i];
    s[i] = med3(hist[0][i], hist[1][i], hist[2][i]);
  }
  primed = true;
  histIdx = (histIdx + 1) % 3;
}

// Returns how many sensors see black. If there are separate black groups, pos is the one
// closest to where the line was last seen, so a stray mark elsewhere is ignored.
int findLine(int &pos) {
  int black = 0, best = 0;
  bool found = false;
  for (int i = 0; i < N;) {
    if (s[i] <= LINE_THRESHOLD) { i++; continue; }
    long sum = 0, total = 0;
    while (i < N && s[i] > LINE_THRESHOLD) {
      long w = s[i] - LINE_THRESHOLD;
      sum += w * WEIGHTS[i]; total += w; black++; i++;
    }
    int p = sum / total;
    if (!found || abs(p - lastPos) < abs(best - lastPos)) { best = p; found = true; }
  }
  if (found) pos = lastPos = best;
  return black;
}

// ===== STATES =====
void startTurn(State st, int d) {
  state = st; dir = d; sweepLimit = SWEEP_COUNTS;
  setMark(markL, markR);
}

void endTurn(int error) {
  state = FOLLOW; prevError = error; lastSide = dir;
  speed = CURVE_SPEED; lostCount = sharpCount = barCount = 0;
}

void follow(int error, int black) {
  // Bar: every sensor black for CONFIRM readings, and not right after the start or the 180.
  if (black == N) {
    if (++barCount >= CONFIRM && since(odoL, odoR) > BAR_IGNORE_COUNTS) {
      if (turnedAround) { drive(0, 0); digitalWrite(MOTOR_NSLP, LOW); state = DONE; }
      else { turnedAround = true; startTurn(TURN180, 1); }
      return;
    }
    speed = max(speed, (float)CURVE_SPEED);            // Never sit still on a bar (e.g. the start bar).
    drive(speed, speed);                               // Not confirmed yet: hold straight.
    return;
  }
  barCount = 0;

  // Line lost: one bad reading keeps the last command, CONFIRM in a row starts a pivot.
  if (black == 0) {
    if (++lostCount >= CONFIRM) startTurn(PIVOT, lastSide);
    return;
  }
  lostCount = 0;

  // Line only on the outer edge: too sharp for a rolling turn, pivot.
  sharpCount = abs(error) > SHARP_ERROR ? sharpCount + 1 : 0;
  if (sharpCount >= CONFIRM) { startTurn(PIVOT, error > 0 ? 1 : -1); return; }

  if (abs(error) > 400) lastSide = error > 0 ? 1 : -1;  // Always the most recent side, never stale.

  float turn = constrain(KP * error + KD * (error - prevError), -MAX_TURN, MAX_TURN);
  prevError = error;
  float target = BASE_SPEED - (float)(BASE_SPEED - CURVE_SPEED) * abs(error) / MAX_ERROR;
  speed = target < speed ? target : min(target, speed + ACCEL);
  drive(speed * (1 - turn), speed * (1 + turn));
}

void pivot(int error, int black) {
  // Done once the line is near center, or has already swung past it.
  if (black > 0 && black < N && error * dir < PIVOT_EXIT) { endTurn(error); return; }
  if (since(markL, markR) > sweepLimit) {              // Turned too far: sweep back the other way.
    dir = -dir; sweepLimit = 2 * SWEEP_COUNTS;
    setMark(markL, markR);
  }
  spin(dir, PIVOT_SPEED);
}

void turn180(int error, int black) {
  int t = since(markL, markR);
  if (t < TURN_BLIND_COUNTS) { spin(dir, TURN_SPEED); return; }  // Fast; ignores bar and line.
  if ((black > 0 && black < N && error * dir < PIVOT_EXIT) || t > TURN_MAX_COUNTS) {
    setMark(odoL, odoR);                                // Bar-ignore distance restarts here.
    endTurn(error);
    return;
  }
  spin(dir, PIVOT_SPEED);                               // Slower final part, lands on the line.
}

// ===== MAIN =====
void setup() {
  ECE3_Init();
  pinMode(LEFT_PWM, OUTPUT); pinMode(RIGHT_PWM, OUTPUT);
  pinMode(LEFT_DIR, OUTPUT); pinMode(RIGHT_DIR, OUTPUT);
  pinMode(MOTOR_NSLP, OUTPUT);
  drive(0, 0);
  digitalWrite(MOTOR_NSLP, HIGH);
  delay(2000);
  setMark(odoL, odoR);
}

void loop() {
  if (state == DONE) return;
  static unsigned long last = 0;
  while (micros() - last < LOOP_US) {}
  last = micros();

  readSensors();
  int error = prevError;
  int black = findLine(error);

  if (state == FOLLOW) follow(error, black);
  else if (state == PIVOT) pivot(error, black);
  else turn180(error, black);
}