#include <Arduino.h>
#include <Wire.h>
#include <smorphi_single.h>
#include <Encoder.h>
#include "HUSKYLENS.h"

Smorphi_single my_robot;
HUSKYLENS huskylens;

extern Adafruit_DCMotor *M11;  // front-left
extern Adafruit_DCMotor *M12;  // front-right
extern Adafruit_DCMotor *M13;  // rear-left
extern Adafruit_DCMotor *M14;  // rear-right

#define TRIG_ALL    15
#define ECHO_FRONT  13
#define ECHO_LEFT   14
#define ECHO_RIGHT  36

const int RED_LED_PIN = 25;
const int GREEN_LED_PIN = 26;

const int RED_COLOR_ID = 1;
int casualtyCount = -1;

const float SEGMENT_1_CM = 30.0;
const float SEGMENT_2_CM = 30.0;
const float SEGMENT_3_CM = 30.0;
const float SEGMENT_4_CM = 25.0;

const unsigned long FINAL_RED_SEARCH_TIMEOUT_MS = 7000;
const unsigned long AR_TAG_READ_TIMEOUT_MS = 7000;
const unsigned long FRONT_WALL_TIMEOUT_MS = 5000;

const float MAX_VALID_CM = 80.0;
const float DEFAULT_WALL_TARGET_CM = 10.0;
const unsigned long CALIBRATION_MS = 5000;
const unsigned long CALIBRATION_SAMPLE_MS = 100;
const int ULTRASONIC_FILTER_SAMPLES = 5;
const unsigned long ULTRASONIC_SAMPLE_DELAY_MS = 10;
const float RANGE_MARGIN_CM = 0.5;
const float FRONT_BLOCKED_MARGIN_CM = 5.0;
const float SAFE_FRONT_STOP_CM = 10.0;

const int FORWARD_SPEED = 30;
const int SEARCH_FORWARD_SPEED = 22;
const int DISTANCE_SPEED = 35;
const int MIN_DISTANCE_SPEED = 25;
const float HEADING_KP_ENC = 0.05;
const float W_LIMIT = 1.0;

float TICKS_PER_CM = 31.0;

const int PIVOT_PWM = 95;
const int PIVOT_START_PWM = 55;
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

struct SensorRange {
  float target;
  float minValue;
  float maxValue;
  float wallThreshold;
  int samples;
};

SensorRange frontRange = {DEFAULT_WALL_TARGET_CM, 0.0, 15.0, 15.0, 0};
SensorRange leftRange = {DEFAULT_WALL_TARGET_CM, 9.5, 10.5, 22.0, 0};
SensorRange rightRange = {DEFAULT_WALL_TARGET_CM, 9.5, 10.5, 22.0, 0};

enum MissionState {
  MISSION_START,
  SEGMENT_1_FORWARD,
  TURN_1_RIGHT,
  SEGMENT_2_FORWARD,
  TURN_2_RIGHT,
  SEGMENT_3_FORWARD,
  TURN_3_LEFT,
  FINAL_FORWARD_SEARCH_RED,
  DETECT_RED_SQUARE,
  READ_PRIMARY_AR_TAG,
  MISSION_DONE,
  MISSION_FAILED
};

MissionState missionState = MISSION_START;
bool missionFinished = false;
bool huskyOk = false;

float readUltrasonicCm(uint8_t echoPin);
bool frontBlocked(float front);

const char *missionStateName(MissionState state) {
  switch (state) {
    case MISSION_START: return "MISSION_START";
    case SEGMENT_1_FORWARD: return "SEGMENT_1_FORWARD";
    case TURN_1_RIGHT: return "TURN_1_RIGHT";
    case SEGMENT_2_FORWARD: return "SEGMENT_2_FORWARD";
    case TURN_2_RIGHT: return "TURN_2_RIGHT";
    case SEGMENT_3_FORWARD: return "SEGMENT_3_FORWARD";
    case TURN_3_LEFT: return "TURN_3_LEFT";
    case FINAL_FORWARD_SEARCH_RED: return "FINAL_FORWARD_SEARCH_RED";
    case DETECT_RED_SQUARE: return "DETECT_RED_SQUARE";
    case READ_PRIMARY_AR_TAG: return "READ_PRIMARY_AR_TAG";
    case MISSION_DONE: return "MISSION_DONE";
    case MISSION_FAILED: return "MISSION_FAILED";
  }
  return "UNKNOWN";
}

void setMissionState(MissionState newState) {
  missionState = newState;
  Serial.print(F("MISSION STATE: "));
  Serial.println(missionStateName(missionState));
}

void setLEDsOff() {
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(GREEN_LED_PIN, LOW);
}

void blinkRedOnce2s() {
  setLEDsOff();
  digitalWrite(RED_LED_PIN, HIGH);
  delay(2000);
  digitalWrite(RED_LED_PIN, LOW);
}

void blinkGreenOnce2s() {
  setLEDsOff();
  digitalWrite(GREEN_LED_PIN, HIGH);
  delay(2000);
  digitalWrite(GREEN_LED_PIN, LOW);
}

void blinkRedError() {
  setLEDsOff();
  for (int i = 0; i < 3; i++) {
    digitalWrite(RED_LED_PIN, HIGH);
    delay(250);
    digitalWrite(RED_LED_PIN, LOW);
    delay(250);
  }
}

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
  Serial.print(left ? F("Turn start: encoder left") : F("Turn start: encoder right"));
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
      Serial.print(F("Turn timeout ticks="));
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
  Serial.print(F("Turn end ticks="));
  Serial.println(averageAbsTurnTicks());
  delay(300);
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

bool frontBlocked(float front) {
  return front > 0.0 && front < frontRange.wallThreshold;
}

bool frontSafetyStop(float front) {
  return front > 0.0 && front < SAFE_FRONT_STOP_CM;
}

void printDistances(const __FlashStringHelper *prefix, float front, float left, float right) {
  Serial.print(prefix);
  Serial.print(F(" front="));
  Serial.print(front, 1);
  Serial.print(F(" left="));
  Serial.print(left, 1);
  Serial.print(F(" right="));
  Serial.println(right, 1);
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
  range.wallThreshold = 22.0;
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

  Serial.println(F("Calibration started"));
  Serial.println(F("Keep robot still for 5 seconds"));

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

  Serial.println(F("Calibration finished"));
  printCalibration(F("Front"), frontRange);
  printCalibration(F("Left "), leftRange);
  printCalibration(F("Right"), rightRange);
}

void moveStraightDistance(float distanceCm, int speed, int directionSign) {
  long target = (long)(fabs(distanceCm) * TICKS_PER_CM);
  reset_encoder_ticks();

  Serial.print(F("Forward segment start distanceCm="));
  Serial.print(distanceCm, 1);
  Serial.print(F(" speed="));
  Serial.println(speed);

  long avg = 0;
  unsigned long lastPrint = 0;
  while (avg < target) {
    float front = readUltrasonicCm(ECHO_FRONT);
    delay(5);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(5);
    float right = readUltrasonicCm(ECHO_RIGHT);

    if (directionSign > 0 && frontSafetyStop(front)) {
      printDistances(F("Forward stopped by front safety"), front, left, right);
      stopRobot();
      return;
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
    float vx = directionSign * cmdSpeed * (1.1f / 100.0f);
    float w = directionSign * HEADING_KP_ENC * (float)((l1 + l4) - (r2 + r3));

    my_robot.Move(vx, 0, clampW(w), 0, 0, 0, 0, 0, 0, 0);

    if (millis() - lastPrint >= 300) {
      lastPrint = millis();
      Serial.print(F("Move ticks="));
      Serial.print(avg);
      Serial.print(F("/"));
      Serial.print(target);
      Serial.print(F(" "));
      printDistances(F("ultra"), front, left, right);
    }

    delay(10);
  }

  stopRobot();
  Serial.println(F("Forward segment end"));
  delay(300);
}

void moveForward(float distanceCm, int speed = DISTANCE_SPEED) {
  moveStraightDistance(distanceCm, speed, 1);
}

bool moveForwardDistanceCm(float targetCm) {
  long target = (long)(fabs(targetCm) * TICKS_PER_CM);
  reset_encoder_ticks();

  Serial.print(F("moveForwardDistanceCm start targetCm="));
  Serial.print(targetCm, 1);
  Serial.print(F(" targetTicks="));
  Serial.println(target);

  long avg = 0;
  unsigned long lastPrint = 0;
  bool reachedTarget = false;

  while (avg < target) {
    float front = readUltrasonicCm(ECHO_FRONT);
    delay(5);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(5);
    float right = readUltrasonicCm(ECHO_RIGHT);

    if (frontSafetyStop(front) || frontBlocked(front)) {
      printDistances(F("moveForwardDistanceCm stopped by front safety"), front, left, right);
      break;
    }

    noInterrupts();
    long l1 = ticks_M1;
    long l4 = ticks_M4;
    long r2 = ticks_M2;
    long r3 = ticks_M3;
    interrupts();

    avg = (labs(l1) + labs(r2) + labs(r3) + labs(l4)) / 4;
    long remaining = target - avg;
    int cmdSpeed = (remaining < target / 4) ? max(FORWARD_SPEED / 2, MIN_DISTANCE_SPEED) : FORWARD_SPEED;
    float vx = cmdSpeed * (1.1f / 100.0f);
    float w = HEADING_KP_ENC * (float)((l1 + l4) - (r2 + r3));

    my_robot.Move(vx, 0, clampW(w), 0, 0, 0, 0, 0, 0, 0);

    if (millis() - lastPrint >= 300) {
      lastPrint = millis();
      Serial.print(F("moveForwardDistanceCm ticks="));
      Serial.print(avg);
      Serial.print(F("/"));
      Serial.print(target);
      Serial.print(F(" "));
      printDistances(F("ultra"), front, left, right);
    }

    delay(10);
  }

  if (avg >= target) {
    reachedTarget = true;
  }

  stopRobot();
  Serial.print(F("moveForwardDistanceCm end reachedTarget="));
  Serial.println(reachedTarget ? F("YES") : F("NO"));
  delay(300);
  return reachedTarget;
}

bool moveForwardCheckingFront(float distanceCm, int speed = DISTANCE_SPEED) {
  long target = (long)(fabs(distanceCm) * TICKS_PER_CM);
  reset_encoder_ticks();

  Serial.print(F("Checked forward start distanceCm="));
  Serial.print(distanceCm, 1);
  Serial.print(F(" speed="));
  Serial.println(speed);

  long avg = 0;
  unsigned long lastPrint = 0;
  while (avg < target) {
    float front = readUltrasonicCm(ECHO_FRONT);
    delay(5);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(5);
    float right = readUltrasonicCm(ECHO_RIGHT);

    if (frontSafetyStop(front) || frontBlocked(front)) {
      printDistances(F("Checked forward stopped"), front, left, right);
      stopRobot();
      return false;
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

    if (millis() - lastPrint >= 300) {
      lastPrint = millis();
      Serial.print(F("Checked move ticks="));
      Serial.print(avg);
      Serial.print(F("/"));
      Serial.print(target);
      Serial.print(F(" "));
      printDistances(F("ultra"), front, left, right);
    }

    delay(10);
  }

  stopRobot();
  Serial.println(F("Checked forward end"));
  delay(300);
  return true;
}

bool moveForwardUntilFrontWallOrTimeout(unsigned long maxTimeMs, int speed = SEARCH_FORWARD_SPEED) {
  Serial.print(F("Move until front wall or timeout start maxTimeMs="));
  Serial.println(maxTimeMs);

  unsigned long startedAt = millis();
  unsigned long lastPrint = 0;

  while (millis() - startedAt < maxTimeMs) {
    float front = readUltrasonicCm(ECHO_FRONT);
    delay(5);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(5);
    float right = readUltrasonicCm(ECHO_RIGHT);

    if (frontSafetyStop(front) || frontBlocked(front)) {
      printDistances(F("Move until wall stopped"), front, left, right);
      stopRobot();
      delay(300);
      return true;
    }

    my_robot.MoveForward(speed);

    if (millis() - lastPrint >= 300) {
      lastPrint = millis();
      printDistances(F("Move until wall"), front, left, right);
    }

    delay(20);
  }

  stopRobot();
  Serial.println(F("Move until front wall timeout"));
  delay(300);
  return false;
}

bool beginHuskyLens() {
  Serial.println(F("HuskyLens init start"));

  for (int i = 0; i < 5; i++) {
    if (huskylens.begin(Wire)) {
      Serial.println(F("HuskyLens connected"));
      huskylens.writeAlgorithm(ALGORITHM_COLOR_RECOGNITION);
      return true;
    }

    Serial.println(F("HuskyLens retry"));
    delay(250);
  }

  Serial.println(F("HuskyLens not connected"));
  return false;
}

bool setHuskyAlgorithm(protocolAlgorithm algorithm, const __FlashStringHelper *name) {
  if (!huskyOk) {
    Serial.println(F("HuskyLens unavailable"));
    return false;
  }

  Serial.print(F("Switch HuskyLens algorithm: "));
  Serial.println(name);
  bool ok = huskylens.writeAlgorithm(algorithm);
  delay(300);
  return ok;
}

bool detectRedSquareOnce() {
  if (!huskyOk) {
    return false;
  }

  if (!huskylens.requestBlocks()) {
    Serial.println(F("HuskyLens color request failed"));
    return false;
  }

  while (huskylens.available()) {
    HUSKYLENSResult result = huskylens.read();
    if (result.command == COMMAND_RETURN_BLOCK) {
      Serial.print(F("Color block ID="));
      Serial.print(result.ID);
      Serial.print(F(" x="));
      Serial.print(result.xCenter);
      Serial.print(F(" y="));
      Serial.print(result.yCenter);
      Serial.print(F(" w="));
      Serial.print(result.width);
      Serial.print(F(" h="));
      Serial.println(result.height);

      if (result.ID == RED_COLOR_ID) {
        Serial.println(F("Red square detected"));
        return true;
      }
    }
  }

  return false;
}

bool detectRedSquareWithTimeout(unsigned long timeoutMs) {
  Serial.println(F("Detect red square start"));
  setHuskyAlgorithm(ALGORITHM_COLOR_RECOGNITION, F("COLOR_RECOGNITION"));

  unsigned long startedAt = millis();
  while (millis() - startedAt < timeoutMs) {
    if (detectRedSquareOnce()) {
      stopRobot();
      blinkRedOnce2s();
      return true;
    }
    delay(100);
  }

  Serial.println(F("Red square detect timeout"));
  return false;
}

bool moveForwardUntilRedDetected(unsigned long timeoutMs) {
  Serial.print(F("moveForwardUntilRedDetected start timeoutMs="));
  Serial.println(timeoutMs);
  setHuskyAlgorithm(ALGORITHM_COLOR_RECOGNITION, F("COLOR_RECOGNITION"));

  unsigned long startedAt = millis();
  unsigned long lastPrint = 0;

  while (millis() - startedAt < timeoutMs) {
    float front = readUltrasonicCm(ECHO_FRONT);
    delay(5);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(5);
    float right = readUltrasonicCm(ECHO_RIGHT);

    if (detectRedSquareOnce()) {
      stopRobot();
      delay(300);
      return true;
    }

    if (frontSafetyStop(front) || frontBlocked(front)) {
      printDistances(F("moveForwardUntilRedDetected stopped by front safety"), front, left, right);
      stopRobot();
      delay(300);
      return false;
    }

    my_robot.MoveForward(SEARCH_FORWARD_SPEED);

    if (millis() - lastPrint >= 300) {
      lastPrint = millis();
      printDistances(F("moveForwardUntilRedDetected"), front, left, right);
    }

    delay(20);
  }

  stopRobot();
  Serial.println(F("moveForwardUntilRedDetected timeout"));
  delay(300);
  return false;
}

bool readPrimaryArTag(unsigned long timeoutMs) {
  Serial.println(F("Read primary AR tag start"));
  if (!setHuskyAlgorithm(ALGORITHM_TAG_RECOGNITION, F("TAG_RECOGNITION"))) {
    return false;
  }

  unsigned long startedAt = millis();
  while (millis() - startedAt < timeoutMs) {
    if (!huskylens.requestBlocks()) {
      Serial.println(F("HuskyLens tag request failed"));
      delay(100);
      continue;
    }

    while (huskylens.available()) {
      HUSKYLENSResult result = huskylens.read();
      if (result.command == COMMAND_RETURN_BLOCK) {
        casualtyCount = result.ID;
        Serial.print(F("AR tag ID="));
        Serial.println(result.ID);
        Serial.print(F("casualtyCount stored="));
        Serial.println(casualtyCount);
        blinkGreenOnce2s();
        return true;
      }
    }

    Serial.println(F("No AR tag detected yet"));
    delay(200);
  }

  Serial.println(F("AR tag read timeout"));
  blinkRedError();
  return false;
}

void completeMission() {
  stopRobot();
  setLEDsOff();
  Serial.println(F("Mission complete - robot stopped permanently"));
  missionFinished = true;
}

void failMission() {
  stopRobot();
  Serial.println(F("Mission failed - robot stopped permanently"));
  missionFinished = true;
}

void runMissionStep() {
  switch (missionState) {
    case MISSION_START:
      Serial.println(F("RoboRoarZ primary disaster zone mission start"));
      setMissionState(SEGMENT_1_FORWARD);
      break;

    case SEGMENT_1_FORWARD:
      moveForwardDistanceCm(SEGMENT_1_CM);
      setMissionState(TURN_1_RIGHT);
      break;

    case TURN_1_RIGHT:
      Serial.println(F("Turn 1 right start"));
      rotateRight90();
      Serial.println(F("Turn 1 right end"));
      setMissionState(SEGMENT_2_FORWARD);
      break;

    case SEGMENT_2_FORWARD:
      moveForwardDistanceCm(SEGMENT_2_CM);
      setMissionState(TURN_2_RIGHT);
      break;

    case TURN_2_RIGHT:
      Serial.println(F("Turn 2 right start"));
      rotateRight90();
      Serial.println(F("Turn 2 right end"));
      setMissionState(SEGMENT_3_FORWARD);
      break;

    case SEGMENT_3_FORWARD:
      moveForwardDistanceCm(SEGMENT_3_CM);
      setMissionState(TURN_3_LEFT);
      break;

    case TURN_3_LEFT:
      Serial.println(F("Turn 3 left start"));
      rotateLeft90();
      Serial.println(F("Turn 3 left end"));
      setMissionState(FINAL_FORWARD_SEARCH_RED);
      break;

    case FINAL_FORWARD_SEARCH_RED:
      if (moveForwardUntilRedDetected(FINAL_RED_SEARCH_TIMEOUT_MS)) {
        blinkRedOnce2s();
        setMissionState(READ_PRIMARY_AR_TAG);
      } else {
        setMissionState(DETECT_RED_SQUARE);
      }
      break;

    case DETECT_RED_SQUARE:
      if (detectRedSquareWithTimeout(3000)) {
        setMissionState(READ_PRIMARY_AR_TAG);
      } else {
        blinkRedError();
        setMissionState(MISSION_FAILED);
      }
      break;

    case READ_PRIMARY_AR_TAG:
      if (readPrimaryArTag(AR_TAG_READ_TIMEOUT_MS)) {
        setMissionState(MISSION_DONE);
      } else {
        setMissionState(MISSION_FAILED);
      }
      break;

    case MISSION_DONE:
      completeMission();
      break;

    case MISSION_FAILED:
      failMission();
      break;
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

  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  setLEDsOff();

  stopRobot();
  calibrateAllSensors();
  huskyOk = beginHuskyLens();

  Serial.println(F("Final mission ready"));
  Serial.print(F("Initial casualtyCount="));
  Serial.println(casualtyCount);
}

void loop() {
  if (missionFinished) {
    stopRobot();
    delay(1000);
    return;
  }

  runMissionStep();
}
