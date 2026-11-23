#include <ECE3.h>

// SENSORS
const int SENSOR_COUNT = 8;
uint16_t rawValues[SENSOR_COUNT];      // Straight from the sensors this loop.
uint16_t sensorValues[SENSOR_COUNT];   // Filtered values. Everything else in the code uses these.
const int weights[SENSOR_COUNT] = {
  -2500, -1800, -1100, -400, 400, 1100, 1800, 2500
};
const uint16_t LINE_THRESHOLD = 1500;
const int MAX_ERROR = 2500;            // Largest possible |error| (outermost sensor weight).

// PHANTOM-READING FILTERS
// 1) Each sensor is the median of its last 3 readings, so one bad reading is thrown out.
// 2) If two separate groups of sensors see black, only the group nearest to where the line
//    just was counts. A stray mark or reflection elsewhere is ignored.
// 3) The pivot only starts after PIVOT_CONFIRM filtered readings in a row ask for it.
const int HISTORY = 3;
uint16_t sensorHistory[HISTORY][SENSOR_COUNT];
int historyIndex = 0;
bool historyPrimed = false;
int lastLinePosition = 0;              // Where the line was last seen (same units as error).

// MOTOR PINS
const int LEFT_PWM = 40, RIGHT_PWM = 39;
const int LEFT_DIR = 29, RIGHT_DIR = 30, MOTOR_NSLP = 31;

// LINE FOLLOWING
// The loop runs at a fixed rate, so KD has the same effect every loop.
const unsigned long LOOP_US = 5000;    // 5 ms per loop (200 loops per second).

// SPEED: full speed when centered, slowing smoothly as the line moves off center.
const int BASE_SPEED = 100;            // Straight-line speed. Raise in steps of ~10.
const int CURVE_SPEED = 50;            // Forward speed when the line is at the outermost sensor.

// PD GAINS (retune if you change BASE_SPEED; faster usually needs a bit more KP and KD).
const float KP = 0.045;                // Steering per unit of error.
const float KD = 0.5;                  // Steering per unit of error change per loop.
                                       // Raise if it weaves on straights, lower if it twitches/buzzes.
const int MAX_STEERING = 80;           // Inside wheel can slow to 0 in a tight curve (never reverses).

// PIVOT: when the line is lost or past SHARP_TURN_THRESHOLD, spin in place.
const int SHARP_TURN_THRESHOLD = 1500; // Lower = pivot more often.
const int PIVOT_CONFIRM = 2;           // Filtered readings in a row needed to start a pivot (~15 ms).
                                       // Raise if it still pivots on glitches, lower if it reacts late.
const int PIVOT_SPEED = 100;           // Wheel speed (each direction) during the zero-radius turn.
// A fast pivot keeps spinning a little after the motors switch, so it ends BEFORE the line
// reaches the center and lets momentum finish the turn. Lower if it stops short, raise if it overshoots.
const int PIVOT_EXIT = 1000;
// SAFETY CAP: a pivot may rotate at most this many encoder counts (TURN_COUNTS 320 is ~180 degrees,
// so 200 is roughly 100-110 degrees). If the line isn't found by then, it sweeps back the other way
// instead of spinning on and ending up facing backwards. Raise if it gives up on real sharp corners.
const int PIVOT_MAX_COUNTS = 200;

// 180 TURN AND STOP (encoder based)
const int TURN_SPEED = 200;
const int TURN_COUNTS = 320;               // Encoder counts per wheel. TUNE THIS.
const unsigned long TURN_TIMEOUT = 3000;   // ms safety stop if encoders fail.
const int BAR_IGNORE_COUNTS = 150;         // Ignore bars this close to the start or the turn.
const int BAR_CONFIRM = 2;                 // Was 3. Filtered all-black readings in a row for a real bar.
                                           // The median filter already rejects single glitches, so 2 here
                                           // still means ~3 raw readings, the same as before.

int previousError = 0;
bool hasPreviousError = false;
int pivotDirection = 0, lastTurnDirection = 1;
int pivotReadings = 0;
int pivotStartLeft = 0, pivotStartRight = 0;  // Encoder counts when the current pivot sweep began.
bool pivotReversed = false;                   // True once the pivot has swept back the other way.
int barReadings = 0;
bool turnedAround = false, finished = false;

// MOTORS: positive speed is forward, negative reverses the wheel.
void setMotor(int pwmPin, int dirPin, int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(dirPin, speed < 0 ? HIGH : LOW);
  analogWrite(pwmPin, speed < 0 ? -speed : speed);
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  setMotor(LEFT_PWM, LEFT_DIR, leftSpeed);
  setMotor(RIGHT_PWM, RIGHT_DIR, rightSpeed);
}

// ENCODERS
void resetEncoders() {
  resetEncoderCount_left();
  resetEncoderCount_right();
}

int encoderDistance() {
  int left = getEncoderCount_left();
  int right = getEncoderCount_right();
  return (abs(left) + abs(right)) / 2;
}

// Start measuring a pivot sweep from the current encoder counts.
void startPivotSweep() {
  pivotStartLeft = getEncoderCount_left();
  pivotStartRight = getEncoderCount_right();
}

// How far the wheels have turned since the current pivot sweep began.
int pivotTravel() {
  return (abs(getEncoderCount_left() - pivotStartLeft) +
          abs(getEncoderCount_right() - pivotStartRight)) / 2;
}

// SENSORS
uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  return max(min(a, b), min(max(a, b), c));
}

// Read the sensors and put the median of the last 3 readings into sensorValues.
void readSensors() {
  ECE3_read_IR(rawValues);
  if (!historyPrimed) {                // First read (or right after the 180): fill the history.
    for (int h = 0; h < HISTORY; h++)
      for (int i = 0; i < SENSOR_COUNT; i++) sensorHistory[h][i] = rawValues[i];
    historyPrimed = true;
  } else {
    for (int i = 0; i < SENSOR_COUNT; i++) sensorHistory[historyIndex][i] = rawValues[i];
  }
  historyIndex = (historyIndex + 1) % HISTORY;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorValues[i] = median3(sensorHistory[0][i], sensorHistory[1][i], sensorHistory[2][i]);
  }
}

// Line position from the sensors that see black. Returns false if none do.
// Neighbouring black sensors form a group; if there is more than one group,
// use the one closest to where the line was last time and ignore the rest.
bool calculateError(int &error) {
  bool found = false;
  int best = 0;
  int i = 0;
  while (i < SENSOR_COUNT) {
    if (sensorValues[i] <= LINE_THRESHOLD) { i++; continue; }
    long weightedSum = 0, totalSignal = 0;
    while (i < SENSOR_COUNT && sensorValues[i] > LINE_THRESHOLD) {
      long signal = sensorValues[i] - LINE_THRESHOLD;
      weightedSum += signal * weights[i];
      totalSignal += signal;
      i++;
    }
    int position = weightedSum / totalSignal;
    if (!found || abs(position - lastLinePosition) < abs(best - lastLinePosition)) {
      best = position;
      found = true;
    }
  }
  if (!found) return false;
  error = best;
  lastLinePosition = best;
  return true;
}

bool allSensorsBlack() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorValues[i] <= LINE_THRESHOLD) return false;
  }
  return true;
}

// PD CONTROLLER: P reacts to the error, D brakes the swing toward the line.
int calculateSteering(int error) {
  float dTerm = hasPreviousError ? KD * (error - previousError) : 0;
  previousError = error;
  hasPreviousError = true;
  int steering = KP * error + dTerm;
  return constrain(steering, -MAX_STEERING, MAX_STEERING);
}

// Spin in place 180 degrees using the wheel encoders.
void turnAround() {
  resetEncoders();
  unsigned long start = millis();
  setMotorSpeeds(-TURN_SPEED, TURN_SPEED);
  while (encoderDistance() < TURN_COUNTS && millis() - start < TURN_TIMEOUT) {}
  setMotorSpeeds(0, 0);
  resetEncoders();        // Encoders now measure distance since the turn.
  lastTurnDirection = 1;  // If the line isn't found yet, keep spinning the same way as the turn.
  historyPrimed = false;  // Old readings are from before the turn (the bar), so start fresh.
  lastLinePosition = 0;
  pivotReadings = 0;
}

void setup() {
  ECE3_Init();
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(LEFT_DIR, OUTPUT);
  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(MOTOR_NSLP, OUTPUT);
  setMotorSpeeds(0, 0);           // No motor power before enabling the driver.
  digitalWrite(MOTOR_NSLP, HIGH);
  resetEncoders();
  delay(2000);
}

void loop() {
  if (finished) return;

  // Wait out the rest of the 5 ms period.
  static unsigned long lastLoop = 0;
  while (micros() - lastLoop < LOOP_US) {}
  lastLoop = micros();

  readSensors();

  // BAR: needs BAR_CONFIRM all-black readings in a row, so a ghost reading can't trigger it.
  if (allSensorsBlack()) {
    barReadings++;
    pivotDirection = 0;
    pivotReadings = 0;
    hasPreviousError = false;
    if (barReadings >= BAR_CONFIRM && encoderDistance() > BAR_IGNORE_COUNTS) {
      if (!turnedAround) {          // First real bar: turn around.
        turnAround();
        turnedAround = true;
      } else {                      // Second real bar: stop.
        setMotorSpeeds(0, 0);
        finished = true;
      }
      return;
    }
    setMotorSpeeds(BASE_SPEED, BASE_SPEED);  // Unconfirmed or ignored bar: drive across.
    return;
  }
  barReadings = 0;

  int error = 0;
  bool lineSeen = calculateError(error);
  // Remember which side the line was last on, in case it disappears.
  if (lineSeen && abs(error) > PIVOT_EXIT) lastTurnDirection = error > 0 ? 1 : -1;

  // PIVOT: start only after PIVOT_CONFIRM readings in a row show the line lost or past
  // SHARP_TURN_THRESHOLD.
  if (pivotDirection == 0) {
    bool wantPivot = !lineSeen || abs(error) > SHARP_TURN_THRESHOLD;
    pivotReadings = wantPivot ? pivotReadings + 1 : 0;
    if (pivotReadings >= PIVOT_CONFIRM) {
      pivotDirection = lastTurnDirection;
      pivotReadings = 0;
      pivotReversed = false;
      startPivotSweep();
    } else if (!lineSeen) {
      // Line missing but not confirmed yet: keep the last motor command, don't react.
      hasPreviousError = false;
      return;
    }
  } else if (lineSeen && error * pivotDirection < PIVOT_EXIT) {
    // End the pivot once the line is within PIVOT_EXIT of center OR has already swung past
    // center to the other side. Before, it only stopped inside +/-PIVOT_EXIT, so a fast spin
    // could skip over that window and keep turning until it faced back the way it came.
    pivotDirection = 0;
  }

  if (pivotDirection != 0) {
    // Safety cap: if one sweep turns too far without finding the line, sweep back once.
    if (!pivotReversed && pivotTravel() > PIVOT_MAX_COUNTS) {
      pivotDirection = -pivotDirection;
      pivotReversed = true;
      startPivotSweep();
    }
    hasPreviousError = false;
    setMotorSpeeds(-pivotDirection * PIVOT_SPEED, pivotDirection * PIVOT_SPEED);
    return;
  }

  int steering = calculateSteering(error);

  // Slow down in proportion to how far off center the line is:
  // BASE_SPEED when centered, CURVE_SPEED at the edge. Fast on straights, controlled in curves.
  int forward = BASE_SPEED - (long)(BASE_SPEED - CURVE_SPEED) * min(abs(error), MAX_ERROR) / MAX_ERROR;

  // Inside wheel slows down (to 0 at most), outside wheel speeds up. Never reverses here.
  setMotorSpeeds(constrain(forward - steering, 0, 255),
                 constrain(forward + steering, 0, 255));
}