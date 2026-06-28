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

const int LED_1_PIN = 18;
const int LED_2_PIN = 19;

const int RED_COLOR_ID = 1;
int casualtyCount = -1;

const float SEGMENT_1_CM = 13.0;
const float SEGMENT_2_CM = 13.0;
const float SEGMENT_3_CM = 13.0;
const float SEGMENT_4_CM = 13.0;
const float SEGMENT_5_CM = 13.0;

const unsigned long RED_SEARCH_TIMEOUT_MS = 8000;
const unsigned long TAG_READ_TIMEOUT_MS = 7000;

const float TICKS_PER_CM = 31.0;
const int FORWARD_SPEED = 30;
const int SEARCH_FORWARD_SPEED = 22;
const int MIN_DISTANCE_SPEED = 25;
const float HEADING_KP_ENC = 0.05;
const float W_LIMIT = 1.0;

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

enum MissionState {
  MISSION_START,
  SEGMENT_1_FORWARD,
  TURN_1_RIGHT,
  SEGMENT_2_FORWARD,
  TURN_2_RIGHT,
  SEGMENT_3_FORWARD,
  TURN_3_LEFT,
  SEGMENT_4_FORWARD,
  TURN_4_LEFT,
  SEGMENT_5_FORWARD,
  FINAL_FORWARD_SEARCH_RED,
  READ_PRIMARY_AR_TAG,
  MISSION_DONE,
  MISSION_FAILED
};

MissionState missionState = MISSION_START;
bool missionFinished = false;
bool huskyOk = false;
bool redReached = false;

const char *missionStateName(MissionState state) {
  switch (state) {
    case MISSION_START: return "MISSION_START";
    case SEGMENT_1_FORWARD: return "SEGMENT_1_FORWARD";
    case TURN_1_RIGHT: return "TURN_1_RIGHT";
    case SEGMENT_2_FORWARD: return "SEGMENT_2_FORWARD";
    case TURN_2_RIGHT: return "TURN_2_RIGHT";
    case SEGMENT_3_FORWARD: return "SEGMENT_3_FORWARD";
    case TURN_3_LEFT: return "TURN_3_LEFT";
    case SEGMENT_4_FORWARD: return "SEGMENT_4_FORWARD";
    case TURN_4_LEFT: return "TURN_4_LEFT";
    case SEGMENT_5_FORWARD: return "SEGMENT_5_FORWARD";
    case FINAL_FORWARD_SEARCH_RED: return "FINAL_FORWARD_SEARCH_RED";
    case READ_PRIMARY_AR_TAG: return "READ_PRIMARY_AR_TAG";
    case MISSION_DONE: return "MISSION_DONE";
    case MISSION_FAILED: return "MISSION_FAILED";
  }
  return "UNKNOWN";
}

void keepLEDsOn() {
  if (redReached) {
    digitalWrite(LED_1_PIN, HIGH);
    digitalWrite(LED_2_PIN, LOW);
    return;
  }

  digitalWrite(LED_1_PIN, HIGH);
  digitalWrite(LED_2_PIN, HIGH);
}

void showRedReachedLED() {
  redReached = true;
  digitalWrite(LED_1_PIN, HIGH);
  digitalWrite(LED_2_PIN, LOW);
}

void blinkRedReachedLED() {
  redReached = true;
  digitalWrite(LED_2_PIN, LOW);

  for (int i = 0; i < 6; i++) {
    digitalWrite(LED_1_PIN, HIGH);
    delay(200);
    digitalWrite(LED_1_PIN, LOW);
    delay(200);
  }

  digitalWrite(LED_1_PIN, HIGH);
}

void setMissionState(MissionState newState) {
  missionState = newState;
  Serial.print(F("MISSION STATE: "));
  Serial.println(missionStateName(missionState));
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
    keepLEDsOn();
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
    keepLEDsOn();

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
      Serial.print(F(" speed="));
      Serial.print(cmdSpeed);
      Serial.print(F(" w="));
      Serial.println(clampW(w), 3);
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

bool beginHuskyLens() {
  Serial.println(F("HuskyLens init start"));
  Wire.begin();

  for (int i = 0; i < 5; i++) {
    if (huskylens.begin(Wire)) {
      Serial.println(F("HuskyLens connected"));
      huskylens.writeAlgorithm(ALGORITHM_COLOR_RECOGNITION);
      delay(300);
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
    huskyOk = beginHuskyLens();
    if (!huskyOk) {
      Serial.println(F("HuskyLens unavailable"));
      return false;
    }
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

bool moveForwardUntilRedDetected(unsigned long timeoutMs) {
  Serial.print(F("moveForwardUntilRedDetected start timeoutMs="));
  Serial.println(timeoutMs);
  if (!setHuskyAlgorithm(ALGORITHM_COLOR_RECOGNITION, F("COLOR_RECOGNITION"))) {
    return false;
  }

  unsigned long startedAt = millis();
  unsigned long lastPrint = 0;

  while (millis() - startedAt < timeoutMs) {
    keepLEDsOn();

    if (detectRedSquareOnce()) {
      stopRobot();
      blinkRedReachedLED();
      delay(300);
      return true;
    }

    my_robot.MoveForward(SEARCH_FORWARD_SPEED);

    if (millis() - lastPrint >= 300) {
      lastPrint = millis();
      Serial.println(F("Searching red while moving forward"));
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
    keepLEDsOn();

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
        return true;
      }
    }

    Serial.println(F("No AR tag detected yet"));
    delay(200);
  }

  Serial.println(F("AR tag read timeout"));
  return false;
}

void completeMission() {
  stopRobot();
  keepLEDsOn();
  Serial.println(F("Mission complete - robot stopped permanently"));
  missionFinished = true;
}

void failMission() {
  stopRobot();
  keepLEDsOn();
  Serial.println(F("Mission failed - robot stopped permanently"));
  missionFinished = true;
}

void runMissionStep() {
  keepLEDsOn();

  switch (missionState) {
    case MISSION_START:
      Serial.println(F("Final2 red reaching mission start"));
      setMissionState(SEGMENT_1_FORWARD);
      break;

    case SEGMENT_1_FORWARD:
      moveForwardDistanceCm(SEGMENT_1_CM);
      setMissionState(TURN_1_RIGHT);
      break;

    case TURN_1_RIGHT:
      Serial.println(F("Turn 1 right"));
      rotateRight90();
      setMissionState(SEGMENT_2_FORWARD);
      break;

    case SEGMENT_2_FORWARD:
      moveForwardDistanceCm(SEGMENT_2_CM);
      setMissionState(TURN_2_RIGHT);
      break;

    case TURN_2_RIGHT:
      Serial.println(F("Turn 2 right"));
      rotateRight90();
      setMissionState(SEGMENT_3_FORWARD);
      break;

    case SEGMENT_3_FORWARD:
      moveForwardDistanceCm(SEGMENT_3_CM);
      setMissionState(TURN_3_LEFT);
      break;

    case TURN_3_LEFT:
      Serial.println(F("Turn 3 left"));
      rotateLeft90();
      setMissionState(SEGMENT_4_FORWARD);
      break;

    case SEGMENT_4_FORWARD:
      moveForwardDistanceCm(SEGMENT_4_CM);
      setMissionState(TURN_4_LEFT);
      break;

    case TURN_4_LEFT:
      Serial.println(F("Turn 4 left"));
      rotateLeft90();
      setMissionState(SEGMENT_5_FORWARD);
      break;

    case SEGMENT_5_FORWARD:
      moveForwardDistanceCm(SEGMENT_5_CM);
      setMissionState(FINAL_FORWARD_SEARCH_RED);
      break;

    case FINAL_FORWARD_SEARCH_RED:
      if (moveForwardUntilRedDetected(RED_SEARCH_TIMEOUT_MS)) {
        setMissionState(READ_PRIMARY_AR_TAG);
      } else {
        setMissionState(MISSION_FAILED);
      }
      break;

    case READ_PRIMARY_AR_TAG:
      if (readPrimaryArTag(TAG_READ_TIMEOUT_MS)) {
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
  my_robot.BeginSmorphi_single();
  encoder_begin();
  reset_encoder_ticks();

  pinMode(LED_1_PIN, OUTPUT);
  pinMode(LED_2_PIN, OUTPUT);
  keepLEDsOn();

  Serial.println(F("Final2 start immediately"));
  Serial.println(F("No calibration. No startup HuskyLens init. No startup wait."));
}

void loop() {
  keepLEDsOn();

  if (missionFinished) {
    stopRobot();
    delay(1000);
    return;
  }

  runMissionStep();
}
