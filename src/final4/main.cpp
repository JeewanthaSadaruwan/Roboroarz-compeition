#include <Arduino.h>
#include <Wire.h>
#include <smorphi_single.h>
#include <Encoder.h>

Smorphi_single my_robot;

extern Adafruit_DCMotor *M11;  // front-left
extern Adafruit_DCMotor *M12;  // front-right
extern Adafruit_DCMotor *M13;  // rear-left
extern Adafruit_DCMotor *M14;  // rear-right

#define TRIG_ALL    15
#define ECHO_FRONT  13
#define ECHO_LEFT   14
#define ECHO_RIGHT  36

const int LED_1_PIN = 18;
const int LED_2_PIN = 19;

int casualtyCount = -1;

const float SEGMENT_1_CM = 13.0;
const float SEGMENT_2_CM = 13.0;
const float SEGMENT_3_CM = 13.0;
const float SEGMENT_4_CM = 13.0;
const float SEGMENT_5_CM = 13.0;

const float TICKS_PER_CM = 31.0;
const int FORWARD_SPEED = 30;
const int CORRECTION_FORWARD_SPEED = 25;
const int MIN_DISTANCE_SPEED = 25;
const float HEADING_KP_ENC = 0.05;
const float W_LIMIT = 1.0;

const unsigned long RED_CELL_WAIT_MS = 5000;
const int ULTRASONIC_FILTER_SAMPLES = 5;
const unsigned long ULTRASONIC_SAMPLE_DELAY_MS = 10;
const unsigned long CONTROL_LOOP_MS = 50;
const unsigned long PRINT_MS = 250;
const int LEFT_OPEN_CONFIRM_COUNT = 3;
const float FIXED_WALL_TARGET_CM = 7.0;
const float RANGE_MARGIN_CM = 2.0;
const float FRONT_BLOCKED_CM = 10.5;
const float SIDE_WALL_MISSING_CM = 22.0;
const float EMERGENCY_FRONT_CM = 6.5;
const float EMERGENCY_BACK_CM = 4.0;
const float OPENING_ADVANCE_CM = 5.0;
const float AFTER_TURN_FORWARD_CM = 6.0;
const float KP_LEFT_WALL = 7.0;
const float KD_LEFT_WALL = 0.8;
const int MIN_TURN_SPEED = 38;
const int MAX_TURN_SPEED = 95;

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
  RED_CELL_WAIT,
  LEFT_WALL_FOLLOW,
  MISSION_DONE,
  MISSION_FAILED
};

MissionState missionState = MISSION_START;
bool missionFinished = false;
bool redReached = false;
bool redCellWaitDone = false;
bool ultrasonicReady = false;
int leftOpenCount = 0;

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
    case RED_CELL_WAIT: return "RED_CELL_WAIT";
    case LEFT_WALL_FOLLOW: return "LEFT_WALL_FOLLOW";
    case MISSION_DONE: return "MISSION_DONE";
    case MISSION_FAILED: return "MISSION_FAILED";
  }
  return "UNKNOWN";
}

void keepLEDsOn() {
  if (missionState == LEFT_WALL_FOLLOW) {
    digitalWrite(LED_1_PIN, LOW);
    digitalWrite(LED_2_PIN, LOW);
    return;
  }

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

void ledsOff() {
  digitalWrite(LED_1_PIN, LOW);
  digitalWrite(LED_2_PIN, LOW);
}

void beginUltrasonicSensors() {
  if (ultrasonicReady) {
    return;
  }

  pinMode(TRIG_ALL, OUTPUT);
  pinMode(ECHO_FRONT, INPUT);
  pinMode(ECHO_LEFT, INPUT);
  pinMode(ECHO_RIGHT, INPUT);
  digitalWrite(TRIG_ALL, LOW);
  ultrasonicReady = true;
  Serial.println(F("Ultrasonic sensors enabled for wall following"));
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
  return front > 0.0 && front < FRONT_BLOCKED_CM;
}

bool leftWallLost(float left) {
  return left >= SIDE_WALL_MISSING_CM;
}

bool rightWallLost(float right) {
  return right >= SIDE_WALL_MISSING_CM;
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

void moveDistanceSignedCm(float targetCm, int speed, int directionSign) {
  long target = (long)(fabs(targetCm) * TICKS_PER_CM);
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
  delay(300);
}

bool moveForwardCheckingFront(float targetCm, int speed = FORWARD_SPEED) {
  long target = (long)(fabs(targetCm) * TICKS_PER_CM);
  reset_encoder_ticks();

  long avg = 0;
  while (avg < target) {
    float front = readUltrasonicCm(ECHO_FRONT);
    if (frontBlocked(front)) {
      Serial.print(F("Checked forward stopped front="));
      Serial.println(front, 1);
      stopRobot();
      delay(300);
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
    delay(10);
  }

  stopRobot();
  delay(300);
  return true;
}

void emergencyEscape() {
  Serial.println(F("EMERGENCY: front too close, escaping"));
  stopRobot();
  delay(100);
  moveDistanceSignedCm(EMERGENCY_BACK_CM, CORRECTION_FORWARD_SPEED, -1);
  rotateRight90();
  stopRobot();
}

void handleLeftOpening() {
  Serial.println(F("Maze: left wall missing, stop and center before left turn"));
  stopRobot();
  moveForwardCheckingFront(OPENING_ADVANCE_CM, CORRECTION_FORWARD_SPEED);
  rotateLeft90();
  moveForwardCheckingFront(AFTER_TURN_FORWARD_CM, CORRECTION_FORWARD_SPEED);
}

void handleFrontBlocked(float right) {
  Serial.println(F("Maze: front blocked"));
  stopRobot();

  if (rightWallLost(right)) {
    Serial.println(F("Maze: right side open, turn right"));
    rotateRight90();
    moveForwardCheckingFront(AFTER_TURN_FORWARD_CM, CORRECTION_FORWARD_SPEED);
  } else {
    Serial.println(F("Maze: dead end, turn around"));
    rotate180Encoder();
  }
}

void leftWallFollowStep() {
  static float previousError = 0.0;
  static unsigned long previousControlMs = 0;
  static unsigned long lastPrint = 0;

  ledsOff();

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
    Serial.println(FRONT_BLOCKED_CM, 1);
    handleFrontBlocked(right);
    previousControlMs = 0;
    previousError = 0.0;
    return;
  }

  const __FlashStringHelper *action = F("FORWARD");
  float minLeft = FIXED_WALL_TARGET_CM - RANGE_MARGIN_CM;
  float maxLeft = FIXED_WALL_TARGET_CM + RANGE_MARGIN_CM;
  float error = left - FIXED_WALL_TARGET_CM;
  int turnSpeed = 0;
  int forwardSpeed = FORWARD_SPEED;

  if (left > maxLeft) {
    action = F("TOO FAR - STEER LEFT");
    float derivative = (error - previousError) / dt;
    turnSpeed = pidTurnSpeed(error, derivative);
    forwardSpeed = CORRECTION_FORWARD_SPEED;
    my_robot.MoveTurnUpLeft(forwardSpeed, turnSpeed);
  } else if (left < minLeft) {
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
    Serial.print(F("WF Front="));
    Serial.print(front, 1);
    Serial.print(F(" Left="));
    Serial.print(left, 1);
    Serial.print(F(" Right="));
    Serial.print(right, 1);
    Serial.print(F(" targetL="));
    Serial.print(FIXED_WALL_TARGET_CM, 1);
    Serial.print(F(" error="));
    Serial.print(error, 1);
    Serial.print(F(" turnSpeed="));
    Serial.print(turnSpeed);
    Serial.print(F(" action="));
    Serial.println(action);
  }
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

void waitAtRedCellBeforeWallFollow() {
  if (redCellWaitDone) {
    return;
  }

  stopRobot();
  showRedReachedLED();
  Serial.println(F("Red flow complete - LED on, wait 5 seconds before wall follow"));
  delay(RED_CELL_WAIT_MS);
  redCellWaitDone = true;
  ledsOff();
  beginUltrasonicSensors();
  Serial.println(F("Starting left wall following"));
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
      casualtyCount = 1;
      Serial.print(F("Camera skipped. casualtyCount stored="));
      Serial.println(casualtyCount);
      setMissionState(RED_CELL_WAIT);
      break;

    case RED_CELL_WAIT:
      waitAtRedCellBeforeWallFollow();
      setMissionState(LEFT_WALL_FOLLOW);
      break;

    case LEFT_WALL_FOLLOW:
      leftWallFollowStep();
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
  Serial.println(F("No calibration. No camera init. No startup wait."));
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
