#include <Arduino.h>
#include <Wire.h>
#include <smorphi_single.h>

Smorphi_single my_robot;

#define TRIG_ALL    15
#define ECHO_RIGHT  36

const float MAX_VALID_CM = 80.0;
const unsigned long RIGHT_CALIBRATION_MS = 5000;
const unsigned long RIGHT_CALIBRATION_SAMPLE_MS = 100;
const float RIGHT_RANGE_MARGIN_CM = 1.0;

float rightMinCm = 9.0;
float rightMaxCm = 11.0;
float rightTargetCm = 10.0;

const int FORWARD_SPEED = 35;
const int CORRECTION_FORWARD_SPEED = 35;
const int SEARCH_FORWARD_SPEED = 25;
const float KP_RIGHT_WALL = 8.0;
const float KD_RIGHT_WALL = 1.5;
const int MIN_TURN_SPEED = 45;
const int MAX_TURN_SPEED = 100;
const unsigned long CONTROL_LOOP_MS = 50;
const unsigned long PRINT_MS = 250;

void stopRobot() {
  my_robot.stopSmorphi_single();
  my_robot.sm_reset_M1();
  delay(40);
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
  return clampTurnSpeed(fabs(error) * KP_RIGHT_WALL + fabs(derivative) * KD_RIGHT_WALL);
}

float readRightUltrasonicCm() {
  digitalWrite(TRIG_ALL, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_ALL, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_ALL, LOW);

  const unsigned long timeout = 25000UL;
  unsigned long duration = pulseIn(ECHO_RIGHT, HIGH, timeout);

  if (duration == 0) {
    return 350.0;
  }

  return duration / 58.0;
}

void calibrateRightSensor() {
  float sum = 0.0;
  float minValue = 9999.0;
  float maxValue = 0.0;
  int count = 0;

  Serial.println(F("Right sensor calibration start"));
  Serial.println(F("Keep robot still for 5 seconds..."));

  unsigned long startedAt = millis();
  unsigned long lastProgress = 0;

  while (millis() - startedAt < RIGHT_CALIBRATION_MS) {
    float right = readRightUltrasonicCm();

    if (right > 0.0 && right < MAX_VALID_CM) {
      sum += right;
      if (right < minValue) {
        minValue = right;
      }
      if (right > maxValue) {
        maxValue = right;
      }
      count++;
    }

    if (millis() - lastProgress >= 1000) {
      lastProgress = millis();
      Serial.print(F("Calibrating right sensor... "));
      Serial.print((millis() - startedAt) / 1000);
      Serial.println(F("s"));
    }

    delay(RIGHT_CALIBRATION_SAMPLE_MS);
  }

  if (count > 0) {
    rightTargetCm = sum / count;
    rightMinCm = rightTargetCm - RIGHT_RANGE_MARGIN_CM;
    rightMaxCm = rightTargetCm + RIGHT_RANGE_MARGIN_CM;
  }

  Serial.println(F("Right sensor calibration complete"));
  Serial.print(F("samples="));
  Serial.print(count);
  Serial.print(F(" avg="));
  Serial.print(rightTargetCm, 1);
  Serial.print(F(" cm min="));
  Serial.print(count > 0 ? minValue : 0.0, 1);
  Serial.print(F(" cm max="));
  Serial.print(count > 0 ? maxValue : 0.0, 1);
  Serial.print(F(" cm range="));
  Serial.print(rightMinCm, 1);
  Serial.print(F("-"));
  Serial.print(rightMaxCm, 1);
  Serial.println(F(" cm"));
}

void rightWallFollowStep() {
  static float previousError = 0.0;
  static unsigned long previousControlMs = 0;
  static unsigned long lastPrint = 0;

  unsigned long now = millis();
  if (previousControlMs != 0 && now - previousControlMs < CONTROL_LOOP_MS) {
    return;
  }

  float dt = previousControlMs == 0 ? (CONTROL_LOOP_MS / 1000.0) : ((now - previousControlMs) / 1000.0);
  previousControlMs = now;

  float right = readRightUltrasonicCm();
  bool wallLost = (right >= MAX_VALID_CM);
  const __FlashStringHelper *action = F("FORWARD");
  float error = 0.0;
  int turnSpeed = 0;
  int forwardSpeed = FORWARD_SPEED;

  if (wallLost) {
    action = F("WALL LOST - STEER RIGHT");
    forwardSpeed = SEARCH_FORWARD_SPEED;
    turnSpeed = MAX_TURN_SPEED;
    my_robot.MoveTurnUpRight(forwardSpeed, turnSpeed);
  } else {
    error = right - rightTargetCm;

    if (right > rightMaxCm) {
      action = F("TOO FAR - STEER RIGHT");
      float derivative = (error - previousError) / dt;
      turnSpeed = pidTurnSpeed(error, derivative);
      forwardSpeed = CORRECTION_FORWARD_SPEED;
      my_robot.MoveTurnUpRight(forwardSpeed, turnSpeed);
    } else if (right < rightMinCm) {
      action = F("TOO CLOSE - STEER LEFT");
      float derivative = (error - previousError) / dt;
      turnSpeed = pidTurnSpeed(error, derivative);
      forwardSpeed = CORRECTION_FORWARD_SPEED;
      my_robot.MoveTurnUpLeft(forwardSpeed, turnSpeed);
    } else {
      my_robot.MoveForward(forwardSpeed);
    }

    previousError = error;
  }

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    Serial.print(F("Right="));
    Serial.print(right, 1);
    Serial.print(F(" cm  target="));
    Serial.print(rightTargetCm, 1);
    Serial.print(F(" range="));
    Serial.print(rightMinCm, 1);
    Serial.print(F("-"));
    Serial.print(rightMaxCm, 1);
    Serial.print(F(" error="));
    Serial.print(error, 1);
    Serial.print(F(" forwardSpeed="));
    Serial.print(forwardSpeed);
    Serial.print(F(" turnSpeed="));
    Serial.print(turnSpeed);
    Serial.print(F("  action="));
    Serial.println(action);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin();
  my_robot.BeginSmorphi_single();

  pinMode(TRIG_ALL, OUTPUT);
  pinMode(ECHO_RIGHT, INPUT);
  digitalWrite(TRIG_ALL, LOW);

  stopRobot();
  calibrateRightSensor();
  Serial.println(F("Testing4: right wall forward following"));
}

void loop() {
  rightWallFollowStep();
}
