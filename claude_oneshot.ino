#include <ECE3.h>

// SENSORS
const int SENSOR_COUNT = 8;
uint16_t sensorValues[SENSOR_COUNT];
const int weights[SENSOR_COUNT] = {
  -2500, -1800, -1100, -400, 400, 1100, 1800, 2500
};
const uint16_t LINE_THRESHOLD = 1500;

// MOTOR PINS
const int LEFT_PWM = 40, RIGHT_PWM = 39;
const int LEFT_DIR = 29, RIGHT_DIR = 30, MOTOR_NSLP = 31;

// LINE FOLLOWING
// The loop runs at a fixed rate, so KD has the same effect every loop.
const unsigned long LOOP_US = 5000;    // 5 ms per loop (200 loops per second).
const float KP = 0.04;                 // Steering per unit of error.
const float KD = 0.4;                  // Steering per unit of error change per loop.
                                       // About 5x the old damping. Raise if it still weaves,
                                       // lower if it twitches/buzzes. 0 turns damping off.
const int BASE_SPEED = 70;
const int PIVOT_SPEED = 100;           // Was 35. Wheel speed (each direction) during the zero-radius turn.
// Two modes, nothing in between:
//   |error| <= SHARP_TURN_THRESHOLD -> curve with BOTH wheels forward (inside wheel never stops).
//   |error| >  SHARP_TURN_THRESHOLD -> zero-radius pivot, wheels opposite.
const int MAX_STEERING = 40;           // Inside wheel never drops below BASE_SPEED - 40 = 30.
const int SHARP_TURN_THRESHOLD = 1400; // Line past sensor 2/5 -> pivot. Lower = pivot more often.
// A fast pivot keeps spinning a little after the motors switch, so it ends BEFORE the line
// reaches the center and lets momentum finish the turn. Lower if it stops short, raise if it overshoots.
const int PIVOT_EXIT = 1000;

// 180 TURN AND STOP (encoder based)
const int TURN_SPEED = 200;                // Was 60. Near full power for a fast 180 (max is 255).
// At high speed the car keeps rotating briefly after the motors stop, so this is set a bit
// short of a true 180 (was 360). Ending slightly short is safe: the pivot finishes the job.
const int TURN_COUNTS = 320;               // Encoder counts per wheel. TUNE THIS.
const unsigned long TURN_TIMEOUT = 3000;   // ms safety stop if encoders fail.
const int BAR_IGNORE_COUNTS = 150;         // Ignore bars this close to the start or the turn.
const int BAR_CONFIRM = 3;                 // All-black readings in a row needed for a real bar.

int previousError = 0;
bool hasPreviousError = false;
int pivotDirection = 0, lastTurnDirection = 1;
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

// SENSORS
// Line position from the sensors that see black. Returns false if none do.
bool calculateError(int &error) {
  long weightedSum = 0, totalSignal = 0;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorValues[i] > LINE_THRESHOLD) {
      long signal = sensorValues[i] - LINE_THRESHOLD;
      weightedSum += signal * weights[i];
      totalSignal += signal;
    }
  }
  if (totalSignal == 0) return false;
  error = weightedSum / totalSignal;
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
  resetEncoders();  // Encoders now measure distance since the turn.
  lastTurnDirection = 1;  // If the line isn't found yet, keep spinning the same way as the turn.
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

  ECE3_read_IR(sensorValues);

  // BAR: needs BAR_CONFIRM all-black readings in a row, so a ghost reading can't trigger it.
  if (allSensorsBlack()) {
    barReadings++;
    pivotDirection = 0;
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

  // PIVOT: start when the line is lost or past SHARP_TURN_THRESHOLD,
  // keep spinning until the line is back inside PIVOT_EXIT.
  if (pivotDirection == 0) {
    if (!lineSeen || abs(error) > SHARP_TURN_THRESHOLD) pivotDirection = lastTurnDirection;
  } else if (lineSeen && abs(error) < PIVOT_EXIT) {
    pivotDirection = 0;
  }

  if (pivotDirection != 0) {
    hasPreviousError = false;
    setMotorSpeeds(-pivotDirection * PIVOT_SPEED, pivotDirection * PIVOT_SPEED);
    return;
  }

  int steering = calculateSteering(error);
  setMotorSpeeds(BASE_SPEED - steering, BASE_SPEED + steering);
}
