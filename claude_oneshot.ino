#include <ECE3.h>

// v8: built from the original (v6-style) program, NOT v7.
// Goal: pivot less often so the car doesn't jolt on sharp corners.
// Changes vs original (all marked "v8"):
//   1. MAX_STEERING 80 -> 130   : PD can steer harder before the line reaches the edge.
//   2. SHARP_TURN_THRESHOLD 2100 -> 2400 : pivot only when the line is nearly gone.
//   3. MIN_WHEEL_SPEED = -60     : inside wheel may reverse slightly during PD steering
//                                  (was clamped at 0), so PD can make tighter turns itself.
// v9: finish-bar detection is lenient so the car stops even when it reaches the end bar at an
//     angle. The turnaround bar keeps the original strict check (>= 7 sensors black at once).

// ---------- SENSORS ----------
const int SENSOR_COUNT = 8;
const int weights[SENSOR_COUNT] = {-2500, -1800, -1100, -400, 400, 1100, 1800, 2500};
const uint16_t LINE_THRESHOLD = 1500;
const int MAX_ERROR = 2500;              // Outermost sensor weight.
uint16_t rawValues[SENSOR_COUNT], sensorHistory[3][SENSOR_COUNT];
uint16_t sensorValues[SENSOR_COUNT];     // Median of last 3 readings per sensor.
uint8_t blackAge[SENSOR_COUNT];          // v9: readings since each sensor last saw black (caps at 255).
int historyIndex = 0, lastLinePosition = 0;
bool historyPrimed = false;

// ---------- MOTOR PINS ----------
const int LEFT_PWM = 40, RIGHT_PWM = 39, LEFT_DIR = 29, RIGHT_DIR = 30;
const int MOTOR_NSLP = 31;  // nSLPL; nSLPR is jumpered to it on the motor board.

// ---------- TUNING ----------
const unsigned long LOOP_US = 5000;      // 5 ms fixed loop.
const int BASE_SPEED = 125, CURVE_SPEED = 75;  // Speed centered / with line at outermost sensor.
const long KP_X1000 = 42, KD_X1000 = 700;      // KP 0.042, KD 0.7 (x1000 for integer math).
const int MAX_STEERING = 130;            // v8 (was 80). Lower toward 100 if twitchy on straights.
const int MIN_WHEEL_SPEED = -60;         // v8 (was 0). More negative = tighter PD turns. 0 = original behavior.
const int SHARP_TURN_THRESHOLD = 2500;   // v8 (was 2100). Lower = pivot more often.
const int PIVOT_CONFIRM = 2;             // Readings in a row needed to start a pivot.
const int PIVOT_SPEED = 160, PIVOT_EXIT = 1300;  // Exit early; momentum finishes the turn.
const int PIVOT_MAX_COUNTS = 200;        // ~100-110 deg, then sweep back the other way.
const int TURN_SPEED = 200, TURN_COUNTS = 320;  // TURN_COUNTS ~180 deg. TUNE THIS.
const unsigned long TURN_TIMEOUT = 3000; // ms safety stop if encoders fail.
const int BAR_IGNORE_COUNTS = 150, BAR_CONFIRM = 2;  // Ignore bars near start/turn; readings to confirm.
// v9: FINISH bar only. A reading counts as the finish bar if FINISH_NOW sensors are black right
// now AND FINISH_SPAN sensors have touched black within the last FINISH_WINDOW readings.
// An angled bar sweeps across the sensors instead of covering them all at once.
const int TURN_BAR_COUNT = 7;    // Turnaround bar: strict, unchanged from before.
const int FINISH_NOW = 5;        // Lower = more tolerant (a normal line covers ~2-3). Try 4 if still missing.
const int FINISH_SPAN = 7;       // Of 8 sensors, how many must have touched the bar recently.
const int FINISH_WINDOW = 12;    // Readings (~60 ms). Raise (e.g. 16-20) for steeper angles.

// ---------- STATE ----------
int previousError = 0, barReadings = 0;
int pivotDirection = 0, lastTurnDirection = 1, pivotReadings = 0;
int pivotStartLeft = 0, pivotStartRight = 0;
bool hasPreviousError = false, pivotReversed = false, turnedAround = false, finished = false;

void setMotor(int pwmPin, int dirPin, int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(dirPin, speed < 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(speed));
}
void setMotorSpeeds(int l, int r) { setMotor(LEFT_PWM, LEFT_DIR, l); setMotor(RIGHT_PWM, RIGHT_DIR, r); }

void resetEncoders() { resetEncoderCount_left(); resetEncoderCount_right(); }
int encoderDistance() { return (abs(getEncoderCount_left()) + abs(getEncoderCount_right())) / 2; }
void startPivotSweep() { pivotStartLeft = getEncoderCount_left(); pivotStartRight = getEncoderCount_right(); }
int pivotTravel() {
  return (abs(getEncoderCount_left() - pivotStartLeft) + abs(getEncoderCount_right() - pivotStartRight)) / 2;
}

void clearBarMemory() { for (int i = 0; i < SENSOR_COUNT; i++) blackAge[i] = 255; }

uint16_t median3(uint16_t a, uint16_t b, uint16_t c) { return max(min(a, b), min(max(a, b), c)); }

// Reads + median-filters the sensors. Returns true if the reading looks like a bar:
// strict before the turnaround, lenient (angle-tolerant) for the finish bar.
bool readSensors() {
  ECE3_read_IR(rawValues);
  int blackCount = 0, recentCount = 0;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (!historyPrimed)
      sensorHistory[0][i] = sensorHistory[1][i] =
          sensorHistory[2][i] = rawValues[i];
    else
      sensorHistory[historyIndex][i] = rawValues[i];

    sensorValues[i] = median3(
        sensorHistory[0][i],
        sensorHistory[1][i],
        sensorHistory[2][i]
    );

    if (sensorValues[i] > LINE_THRESHOLD) {
      blackCount++;
      blackAge[i] = 0;
    } else if (blackAge[i] < 255) {
      blackAge[i]++;
    }
    if (blackAge[i] < FINISH_WINDOW)
      recentCount++;
  }

  historyPrimed = true;
  historyIndex = (historyIndex + 1) % 3;

  if (!turnedAround) return blackCount >= TURN_BAR_COUNT;
  return blackCount >= FINISH_NOW && recentCount >= FINISH_SPAN;
}

// Weighted line position. With several black groups, uses the one nearest the last position.
bool calculateError(int &error) {
  bool found = false;
  int best = 0, i = 0;
  while (i < SENSOR_COUNT) {
    if (sensorValues[i] <= LINE_THRESHOLD) { i++; continue; }
    long weightedSum = 0, totalSignal = 0;
    for (; i < SENSOR_COUNT && sensorValues[i] > LINE_THRESHOLD; i++) {
      long signal = sensorValues[i] - LINE_THRESHOLD;
      weightedSum += signal * weights[i];
      totalSignal += signal;
    }
    int position = weightedSum / totalSignal;
    if (!found || abs(position - lastLinePosition) < abs(best - lastLinePosition)) { best = position; found = true; }
  }
  if (found) error = lastLinePosition = best;
  return found;
}

int calculateSteering(int error) {
  long d = hasPreviousError ? KD_X1000 * (error - previousError) : 0;
  previousError = error;  hasPreviousError = true;
  return constrain((KP_X1000 * error + d) / 1000, -MAX_STEERING, MAX_STEERING);
}

void turnAround() {
  resetEncoders();
  unsigned long start = millis();
  setMotorSpeeds(-TURN_SPEED, TURN_SPEED);
  while (encoderDistance() < TURN_COUNTS && millis() - start < TURN_TIMEOUT) {}
  setMotorSpeeds(0, 0);  resetEncoders();
  lastTurnDirection = 1;
  historyPrimed = false;  // Drop pre-turn (bar) readings.
  clearBarMemory();       // v9: forget the first bar so it can't count toward the finish.
  lastLinePosition = pivotReadings = barReadings = 0;  // Start fresh after the turn.
}

void setup() {
  ECE3_Init();
  pinMode(LEFT_PWM, OUTPUT);  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(LEFT_DIR, OUTPUT);  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(MOTOR_NSLP, OUTPUT);
  setMotorSpeeds(0, 0);  // Motors off before enabling the driver.
  digitalWrite(MOTOR_NSLP, HIGH);
  clearBarMemory();
  resetEncoders();  delay(2000);
}

void loop() {
  if (finished) return;
  static unsigned long lastLoop = 0;
  while (micros() - lastLoop < LOOP_US) {}  lastLoop = micros();

  // BAR: first confirmed bar = 180 turn, second = stop. Otherwise drive across.
  if (readSensors()) {
    pivotDirection = pivotReadings = 0;
    hasPreviousError = false;
    if (++barReadings >= BAR_CONFIRM && encoderDistance() > BAR_IGNORE_COUNTS) {
      if (turnedAround) { setMotorSpeeds(0, 0); finished = true; }  // Second bar: stop.
      else { turnAround(); turnedAround = true; }
    } else setMotorSpeeds(BASE_SPEED, BASE_SPEED);
    return;
  }
  barReadings = 0;

  int error = 0;
  bool lineSeen = calculateError(error);
  if (lineSeen && abs(error) > PIVOT_EXIT) lastTurnDirection = error > 0 ? 1 : -1;

  // PIVOT: start after PIVOT_CONFIRM readings of line lost / past threshold.
  if (pivotDirection == 0) {
    pivotReadings = (!lineSeen || abs(error) > SHARP_TURN_THRESHOLD) ? pivotReadings + 1 : 0;
    if (pivotReadings >= PIVOT_CONFIRM) {
      pivotDirection = lastTurnDirection;  pivotReadings = 0;
      pivotReversed = false;  startPivotSweep();
    } else if (!lineSeen) {  // Unconfirmed loss: hold last motor command.
      hasPreviousError = false;
      return;
    }
  } else if (lineSeen && error * pivotDirection < PIVOT_EXIT) {
    pivotDirection = 0;      // Line near center or swung past it.
  }

  if (pivotDirection != 0) {
    if (!pivotReversed && pivotTravel() > PIVOT_MAX_COUNTS) {  // Safety cap: sweep back once.
      pivotDirection = -pivotDirection;  pivotReversed = true;  startPivotSweep();
    }
    hasPreviousError = false;
    setMotorSpeeds(-pivotDirection * PIVOT_SPEED, pivotDirection * PIVOT_SPEED);
    return;
  }

  // PD steering; slow from BASE_SPEED (centered) to CURVE_SPEED (edge).
  // v8: inside wheel may reverse down to MIN_WHEEL_SPEED for tighter turns without pivoting.
  int steering = calculateSteering(error);
  int forward = BASE_SPEED - (long)(BASE_SPEED - CURVE_SPEED) * abs(error) / MAX_ERROR;
  setMotorSpeeds(constrain(forward - steering, MIN_WHEEL_SPEED, 255),
                 constrain(forward + steering, MIN_WHEEL_SPEED, 255));
}