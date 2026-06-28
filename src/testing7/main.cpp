#include <Arduino.h>
#include <Wire.h>
#include <smorphi_single.h>
#include <Encoder.h>

/*
 * Tuning checklist:
 * 1. Tune left 90 degree time.
 * 2. Tune right 90 degree time.
 * 3. Tune emergency trigger if needed.
 * 4. Tune after-turn forward distance if needed.
 * 5. Tune speed if it still hits walls.
 */

Smorphi_single my_robot;

extern Adafruit_DCMotor *M11;  // front-left
extern Adafruit_DCMotor *M12;  // front-right
extern Adafruit_DCMotor *M13;  // rear-left
extern Adafruit_DCMotor *M14;  // rear-right

#define TRIG_ALL    15
#define ECHO_FRONT  13
#define ECHO_LEFT   14
#define ECHO_RIGHT  36

const float MAX_VALID_CM = 80.0;
const float DEFAULT_WALL_TARGET_CM = 10.0;
const unsigned long CALIBRATION_MS = 5000;
const unsigned long CALIBRATION_SAMPLE_MS = 100;
const int ULTRASONIC_FILTER_SAMPLES = 5;
const unsigned long ULTRASONIC_SAMPLE_DELAY_MS = 10;
const int LEFT_OPEN_CONFIRM_COUNT = 3;
const float RANGE_MARGIN_CM = 0.5;
const float FRONT_BLOCKED_MARGIN_CM = 5.0;
const float EMERGENCY_FRONT_CM = 6.5;
const float EMERGENCY_BACK_CM = 4.0;
const float SIDE_WALL_MISSING_CM = 22.0;

const int FORWARD_SPEED = 35;
const int CORRECTION_FORWARD_SPEED = 35;
const int FRONT_CAUTION_SPEED = 18;
const float KP_LEFT_WALL = 16.0;
const float KD_LEFT_WALL = 2.0;
const int MIN_TURN_SPEED = 65;
const int MAX_TURN_SPEED = 130;
const unsigned long CONTROL_LOOP_MS = 50;
const unsigned long PRINT_MS = 250;

float TICKS_PER_CM = 31.0;
const int DISTANCE_SPEED = 40;
const int MIN_DISTANCE_SPEED = 25;
const float HEADING_KP_ENC = 0.05;
const float W_LIMIT = 1.0;

const int PIVOT_PWM = 95;
const int PIVOT_START_PWM = 55;
const unsigned long ROTATE_LEFT_90_MS = 1500;
const unsigned long ROTATE_RIGHT_90_MS = 1500;
const unsigned long RAMP_STEP_MS = 25;
const unsigned long TURN_TIMEOUT_MS = 5000;
const unsigned long TURN_PRINT_MS = 250;
const long TURN_LEFT_90_TICKS = 220;
const long TURN_RIGHT_90_TICKS = 220;
const long TURN_180_TICKS = TURN_RIGHT_90_TICKS * 2;

const float FL_TRIM = 1.00;
const float FR_TRIM = 1.00;
const float RL_TRIM = 1.00;
const float RR_TRIM = 1.00;

const float OPENING_ADVANCE_CM = 5.0;
const float AFTER_TURN_FORWARD_CM = 10.0;
struct SensorRange {
  float target;
  float minValue;
  float maxValue;
  float wallThreshold;
  int samples;
};

SensorRange frontRange = {DEFAULT_WALL_TARGET_CM, 0.0, 15.0, 15.0, 0};
SensorRange leftRange = {DEFAULT_WALL_TARGET_CM, 9.0, 11.0, 35.0, 0};
SensorRange rightRange = {DEFAULT_WALL_TARGET_CM, 9.0, 11.0, 35.0, 0};

int leftOpenCount = 0;

float readUltrasonicCmRaw(uint8_t echoPin);
float readUltrasonicCm(uint8_t echoPin);
bool frontBlocked(float front);

void stopRobot() {
  my_robot.stopSmorphi_single();
  my_robot.sm_reset_M1();
  delay(100);
}

float clampW(float w) {
  if (w > W_LIMIT) {
    return W_LIMIT;
  }
  if (w < -W_LIMIT) {
    return -W_LIMIT;
  }
  return w;
}

int clampTurnSpeed(float turnSpeed) {
  int speed = (int)turnSpeed;
  if (speed < MIN_TURN_SPEED) {
    return MIN_TURN_SPEED;
  }
  if (speed > MAX_TURN_SPEED) {
    return MAX_TURN_SPEED;
  }
  return speed;
}

int pidTurnSpeed(float error, float derivative) {
  return clampTurnSpeed(fabs(error) * KP_LEFT_WALL + fabs(derivative) * KD_LEFT_WALL);
}

int trimmedPwm(int basePwm, float trim) {
  int pwm = (int)(basePwm * trim);
  if (pwm < 0) {
    return 0;
  }
  if (pwm > 255) {
    return 255;
  }
  return pwm;
}

void setPivotMotorSpeeds(int basePwm) {
  M11->setSpeed(trimmedPwm(basePwm, FL_TRIM));
  M12->setSpeed(trimmedPwm(basePwm, FR_TRIM));
  M13->setSpeed(trimmedPwm(basePwm, RL_TRIM));
  M14->setSpeed(trimmedPwm(basePwm, RR_TRIM));
}

void startRotateLeft(int pwm = PIVOT_PWM) {
  setPivotMotorSpeeds(pwm);
  M11->run(BACKWARD);
  M12->run(FORWARD);
  M13->run(BACKWARD);
  M14->run(FORWARD);
}

void startRotateRight(int pwm = PIVOT_PWM) {
  setPivotMotorSpeeds(pwm);
  M11->run(FORWARD);
  M12->run(BACKWARD);
  M13->run(FORWARD);
  M14->run(BACKWARD);
}

void rotateFor(bool left, unsigned long durationMs, int targetPwm = PIVOT_PWM) {
  Serial.print(left ? F("Rotate left 90") : F("Rotate right 90"));
  Serial.print(F(" pwm="));
  Serial.print(targetPwm);
  Serial.print(F(" durationMs="));
  Serial.println(durationMs);

  for (int pwm = PIVOT_START_PWM; pwm <= targetPwm; pwm += 5) {
    if (left) {
      startRotateLeft(pwm);
    } else {
      startRotateRight(pwm);
    }
    delay(RAMP_STEP_MS);
  }

  delay(durationMs);

  for (int pwm = targetPwm; pwm >= PIVOT_START_PWM; pwm -= 5) {
    setPivotMotorSpeeds(pwm);
    delay(RAMP_STEP_MS);
  }

  stopRobot();
}

long averageAbsTurnTicks() {
  noInterrupts();
  long m1 = ticks_M1;
  long m2 = ticks_M2;
  long m3 = ticks_M3;
  long m4 = ticks_M4;
  interrupts();

  return (labs(m1) + labs(m2) + labs(m3) + labs(m4)) / 4;
}

void rotateEncoder(bool left, long targetTicks, int targetPwm = PIVOT_PWM) {
  Serial.print(left ? F("Encoder rotate left") : F("Encoder rotate right"));
  Serial.print(F(" pwm="));
  Serial.print(targetPwm);
  Serial.print(F(" targetTicks="));
  Serial.println(targetTicks);

  reset_encoder_ticks();

  unsigned long startedAt = millis();
  unsigned long lastPrint = 0;
  unsigned long lastRamp = startedAt;
  int pwm = PIVOT_START_PWM;

  while (averageAbsTurnTicks() < targetTicks) {
    unsigned long now = millis();
    if (now - startedAt >= TURN_TIMEOUT_MS) {
      Serial.print(F("Encoder turn timeout ticks="));
      Serial.print(averageAbsTurnTicks());
      Serial.print(F(" target="));
      Serial.println(targetTicks);
      break;
    }

    if (now - lastRamp >= RAMP_STEP_MS && pwm < targetPwm) {
      lastRamp = now;
      pwm += 5;
      if (pwm > targetPwm) {
        pwm = targetPwm;
      }
    }

    if (left) {
      startRotateLeft(pwm);
    } else {
      startRotateRight(pwm);
    }

    if (now - lastPrint >= TURN_PRINT_MS) {
      lastPrint = now;
      Serial.print(F("Turn ticks="));
      Serial.print(averageAbsTurnTicks());
      Serial.print(F("/"));
      Serial.println(targetTicks);
    }

    delay(10);
  }

  stopRobot();

  Serial.print(F("Encoder turn stopped ticks="));
  Serial.println(averageAbsTurnTicks());
}

void rotateLeft90Encoder() {
  rotateEncoder(true, TURN_LEFT_90_TICKS);
}

void rotateRight90Encoder() {
  rotateEncoder(false, TURN_RIGHT_90_TICKS);
}

void rotate180Encoder() {
  rotateEncoder(false, TURN_180_TICKS);
}

void rotateLeft90() {
  rotateLeft90Encoder();
}

void rotateRight90() {
  rotateRight90Encoder();
}

void moveStraightDistance(float distanceCm, int speed, int directionSign) {
  long target = (long)(fabs(distanceCm) * TICKS_PER_CM);
  reset_encoder_ticks();

  long avg = 0;
  while (avg < target) {
    noInterrupts();
    long l1 = ticks_M1;
    long l4 = ticks_M4;
    long r2 = ticks_M2;
    long r3 = ticks_M3;
    interrupts();

    avg = (labs(l1) + labs(r2) + labs(r3) + labs(l4)) / 4;
    long remaining = target - avg;
    int cmdSpeed = (remaining < target / 4) ? max(speed / 2, MIN_DISTANCE_SPEED) : speed;
    float vx = directionSign * cmdSpeed * (1.1f / 100.0f);
    float w = directionSign * HEADING_KP_ENC * (float)((l1 + l4) - (r2 + r3));

    my_robot.Move(vx, 0, clampW(w), 0, 0, 0, 0, 0, 0, 0);
    delay(10);
  }

  stopRobot();
}

void moveForward(float distanceCm, int speed = DISTANCE_SPEED) {
  moveStraightDistance(distanceCm, speed, 1);
}

void emergencyEscape() {
  Serial.println(F("EMERGENCY: front too close, escaping"));
  stopRobot();
  delay(100);
  moveStraightDistance(EMERGENCY_BACK_CM, FRONT_CAUTION_SPEED, -1);
  stopRobot();
  delay(100);
  rotateRight90();
  stopRobot();
  delay(100);
}

bool moveForwardCheckingFront(float distanceCm, int speed = DISTANCE_SPEED) {
  long target = (long)(fabs(distanceCm) * TICKS_PER_CM);
  reset_encoder_ticks();

  long avg = 0;
  unsigned long lastFrontCheck = 0;
  while (avg < target) {
    if (millis() - lastFrontCheck >= 50) {
      lastFrontCheck = millis();
      float front = readUltrasonicCm(ECHO_FRONT);
      if (frontBlocked(front)) {
        Serial.print(F("Center move stopped by front wall: front="));
        Serial.print(front, 1);
        Serial.print(F(" threshold="));
        Serial.println(frontRange.wallThreshold, 1);
        stopRobot();
        return false;
      }
    }

    noInterrupts();
    long l1 = ticks_M1;
    long l4 = ticks_M4;
    long r2 = ticks_M2;
    long r3 = ticks_M3;
    interrupts();

    avg = (labs(l1) + labs(r2) + labs(r3) + labs(l4)) / 4;
    long remaining = target - avg;
    int cmdSpeed = (remaining < target / 4) ? max(speed / 2, MIN_DISTANCE_SPEED) : speed;
    float vx = cmdSpeed * (1.1f / 100.0f);
    float w = HEADING_KP_ENC * (float)((l1 + l4) - (r2 + r3));

    my_robot.Move(vx, 0, clampW(w), 0, 0, 0, 0, 0, 0, 0);
    delay(10);
  }

  stopRobot();
  return true;
}

float readUltrasonicCmRaw(uint8_t echoPin) {
  digitalWrite(TRIG_ALL, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_ALL, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_ALL, LOW);

  const unsigned long timeout = 25000UL;
  unsigned long duration = pulseIn(echoPin, HIGH, timeout);

  if (duration == 0) {
    return 350.0;
  }

  return duration / 58.0;
}

float readUltrasonicCm(uint8_t echoPin) {
  float samples[ULTRASONIC_FILTER_SAMPLES];

  for (int i = 0; i < ULTRASONIC_FILTER_SAMPLES; i++) {
    samples[i] = readUltrasonicCmRaw(echoPin);
    if (i < ULTRASONIC_FILTER_SAMPLES - 1) {
      delay(ULTRASONIC_SAMPLE_DELAY_MS);
    }
  }

  for (int i = 0; i < ULTRASONIC_FILTER_SAMPLES - 1; i++) {
    for (int j = i + 1; j < ULTRASONIC_FILTER_SAMPLES; j++) {
      if (samples[j] < samples[i]) {
        float temp = samples[i];
        samples[i] = samples[j];
        samples[j] = temp;
      }
    }
  }

  return samples[ULTRASONIC_FILTER_SAMPLES / 2];
}

void addSample(SensorRange &range, float value) {
  if (value <= 0.0 || value >= MAX_VALID_CM) {
    return;
  }

  range.target += value;
  range.samples++;
}

void finishSideCalibration(SensorRange &range, float fallbackTarget) {
  if (range.samples > 0) {
    range.target = range.target / range.samples;
  } else {
    range.target = fallbackTarget;
  }

  range.minValue = range.target - RANGE_MARGIN_CM;
  range.maxValue = range.target + RANGE_MARGIN_CM;
  range.wallThreshold = SIDE_WALL_MISSING_CM;
}

void finishFrontCalibration(SensorRange &range, float wallTargetCm) {
  if (range.samples > 0) {
    range.target = range.target / range.samples;
  } else {
    range.target = 0.0;
  }

  range.minValue = 0.0;
  range.maxValue = wallTargetCm + FRONT_BLOCKED_MARGIN_CM;
  range.wallThreshold = range.maxValue;
}

void printCalibration(const __FlashStringHelper *name, const SensorRange &range) {
  Serial.print(name);
  Serial.print(F(" samples="));
  Serial.print(range.samples);
  Serial.print(F(" target="));
  Serial.print(range.target, 1);
  Serial.print(F(" range="));
  Serial.print(range.minValue, 1);
  Serial.print(F("-"));
  Serial.print(range.maxValue, 1);
  Serial.print(F(" wallThreshold="));
  Serial.print(range.wallThreshold, 1);
  Serial.println(F(" cm"));
}

void calibrateAllSensors() {
  frontRange.target = 0.0;
  leftRange.target = 0.0;
  rightRange.target = 0.0;
  frontRange.samples = 0;
  leftRange.samples = 0;
  rightRange.samples = 0;

  Serial.println(F("Maze sensor calibration start"));
  Serial.println(F("Keep robot still for 5 seconds..."));

  unsigned long startedAt = millis();
  unsigned long lastProgress = 0;

  while (millis() - startedAt < CALIBRATION_MS) {
    float front = readUltrasonicCm(ECHO_FRONT);
    delay(20);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(20);
    float right = readUltrasonicCm(ECHO_RIGHT);

    addSample(frontRange, front);
    addSample(leftRange, left);
    addSample(rightRange, right);

    if (millis() - lastProgress >= 1000) {
      lastProgress = millis();
      Serial.print(F("Calibrating sensors... "));
      Serial.print((millis() - startedAt) / 1000);
      Serial.println(F("s"));
    }

    delay(CALIBRATION_SAMPLE_MS);
  }

  finishSideCalibration(leftRange, DEFAULT_WALL_TARGET_CM);
  finishSideCalibration(rightRange, DEFAULT_WALL_TARGET_CM);
  float wallTargetCm = (leftRange.target + rightRange.target) / 2.0;
  finishFrontCalibration(frontRange, wallTargetCm);

  Serial.println(F("Maze sensor calibration complete"));
  printCalibration(F("Front"), frontRange);
  printCalibration(F("Left "), leftRange);
  printCalibration(F("Right"), rightRange);
}

bool frontBlocked(float front) {
  return front > 0.0 && front < frontRange.wallThreshold;
}

bool leftWallLost(float left) {
  return left >= leftRange.wallThreshold;
}

bool rightWallLost(float right) {
  return right >= rightRange.wallThreshold;
}

void handleLeftOpening() {
  Serial.println(F("Maze: left wall missing, stop and center before left turn"));
  stopRobot();
  moveForwardCheckingFront(OPENING_ADVANCE_CM);
  rotateLeft90();
  moveForwardCheckingFront(AFTER_TURN_FORWARD_CM);
}

void handleFrontBlocked(float right) {
  Serial.println(F("Maze: front blocked"));
  stopRobot();

  if (rightWallLost(right)) {
    Serial.println(F("Maze: right side open, turn right"));
    rotateRight90();
    moveForwardCheckingFront(AFTER_TURN_FORWARD_CM);
  } else {
    Serial.println(F("Maze: dead end, turn around"));
    rotate180Encoder();
  }
}

void leftWallFollowStep() {
  static float previousError = 0.0;
  static unsigned long previousControlMs = 0;
  static unsigned long lastPrint = 0;

  unsigned long now = millis();
  if (previousControlMs != 0 && now - previousControlMs < CONTROL_LOOP_MS) {
    return;
  }

  float dt = previousControlMs == 0 ? (CONTROL_LOOP_MS / 1000.0) : ((now - previousControlMs) / 1000.0);
  previousControlMs = now;

  float front = readUltrasonicCm(ECHO_FRONT);
  delay(10);
  float left = readUltrasonicCm(ECHO_LEFT);
  delay(10);
  float right = readUltrasonicCm(ECHO_RIGHT);

  if (front > 0.0 && front < EMERGENCY_FRONT_CM) {
    emergencyEscape();
    previousControlMs = 0;
    previousError = 0.0;
    return;
  }

  if (leftWallLost(left)) {
    leftOpenCount++;
    if (leftOpenCount == 1) {
      Serial.println(F("Left opening suspected"));
    }

    if (leftOpenCount >= LEFT_OPEN_CONFIRM_COUNT) {
      Serial.println(F("Left opening confirmed"));
      leftOpenCount = 0;
      handleLeftOpening();
      previousControlMs = 0;
      previousError = 0.0;
      return;
    }

    stopRobot();
    previousControlMs = 0;
    previousError = 0.0;
    return;
  } else if (leftOpenCount > 0) {
    leftOpenCount = 0;
  }

  if (frontBlocked(front)) {
    Serial.print(F("Front blocked check: front="));
    Serial.print(front, 1);
    Serial.print(F(" threshold="));
    Serial.println(frontRange.wallThreshold, 1);
    handleFrontBlocked(right);
    previousControlMs = 0;
    previousError = 0.0;
    return;
  }

  const __FlashStringHelper *action = F("FORWARD");
  float error = left - leftRange.target;
  int turnSpeed = 0;
  int forwardSpeed = FORWARD_SPEED;

  if (left > leftRange.maxValue) {
    action = F("TOO FAR - STEER LEFT");
    float derivative = (error - previousError) / dt;
    turnSpeed = pidTurnSpeed(error, derivative);
    forwardSpeed = CORRECTION_FORWARD_SPEED;
    my_robot.MoveTurnUpLeft(forwardSpeed, turnSpeed);
  } else if (left < leftRange.minValue) {
    action = F("TOO CLOSE - STEER RIGHT");
    float derivative = (error - previousError) / dt;
    turnSpeed = pidTurnSpeed(error, derivative);
    forwardSpeed = CORRECTION_FORWARD_SPEED;
    my_robot.MoveTurnUpRight(forwardSpeed, turnSpeed);
  } else {
    my_robot.MoveForward(forwardSpeed);
  }

  previousError = error;

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    Serial.print(F("Front="));
    Serial.print(front, 1);
    Serial.print(F(" Left="));
    Serial.print(left, 1);
    Serial.print(F(" Right="));
    Serial.print(right, 1);
    Serial.print(F(" targetL="));
    Serial.print(leftRange.target, 1);
    Serial.print(F(" rangeL="));
    Serial.print(leftRange.minValue, 1);
    Serial.print(F("-"));
    Serial.print(leftRange.maxValue, 1);
    Serial.print(F(" error="));
    Serial.print(error, 1);
    Serial.print(F(" forwardSpeed="));
    Serial.print(forwardSpeed);
    Serial.print(F(" turnSpeed="));
    Serial.print(turnSpeed);
    Serial.print(F(" action="));
    Serial.println(action);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin();
  my_robot.BeginSmorphi_single();
  encoder_begin();
  reset_encoder_ticks();

  pinMode(TRIG_ALL, OUTPUT);
  pinMode(ECHO_FRONT, INPUT);
  pinMode(ECHO_LEFT, INPUT);
  pinMode(ECHO_RIGHT, INPUT);
  digitalWrite(TRIG_ALL, LOW);

  stopRobot();
  calibrateAllSensors();
  Serial.println(F("Testing3: left wall maze following ready"));
}

void loop() {
  leftWallFollowStep();
}
