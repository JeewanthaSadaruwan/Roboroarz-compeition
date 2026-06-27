#include <Arduino.h>
#include <Wire.h>
#include <smorphi_single.h>
#include <Encoder.h>

Smorphi_single my_robot;

// These four motor pointers are created by the Smorphi library for motor
// shield 1 at I2C address 0x60.
extern Adafruit_DCMotor *M11;  // front-left
extern Adafruit_DCMotor *M12;  // front-right
extern Adafruit_DCMotor *M13;  // rear-left
extern Adafruit_DCMotor *M14;  // rear-right

// ============================= Forward =============================
float TICKS_PER_CM = 31.0;  // Tune this for your floor/wheel setup.
const int DEFAULT_SPEED = 40;
const int MIN_SPEED = 25;
const float HEADING_KP_ENC = 0.05;
const float W_LIMIT = 1.0;

// ============================= Rotation =============================
const int PIVOT_PWM = 95;
const int PIVOT_START_PWM = 55;
const unsigned long ROTATE_90_MS = 1500;
const unsigned long RAMP_STEP_MS = 25;

// Tune these if the robot drifts while rotating.
const float FL_TRIM = 1.00;
const float FR_TRIM = 1.00;
const float RL_TRIM = 1.00;
const float RR_TRIM = 1.00;

void stopRobot() {
  my_robot.stopSmorphi_single();
  my_robot.sm_reset_M1();
  delay(100);
}

float clampTurn(float w) {
  if (w > W_LIMIT) {
    return W_LIMIT;
  }
  if (w < -W_LIMIT) {
    return -W_LIMIT;
  }
  return w;
}

void moveStraightDistance(float distanceCm, int speed, int directionSign) {
  long target = (long)(abs(distanceCm) * TICKS_PER_CM);
  reset_encoder_ticks();

  long avg = 0;
  while (avg < target) {
    noInterrupts();
    long l1 = ticks_M1;
    long l4 = ticks_M4;
    long r2 = ticks_M2;
    long r3 = ticks_M3;
    interrupts();

    avg = (l1 + r2 + r3 + l4) / 4;
    long remaining = target - avg;
    int cmdSpeed = (remaining < target / 4) ? max(speed / 2, MIN_SPEED) : speed;
    float vx = directionSign * cmdSpeed * (1.1f / 100.0f);
    float w = directionSign * HEADING_KP_ENC * (float)((l1 + l4) - (r2 + r3));
    w = clampTurn(w);

    my_robot.Move(vx, 0, w, 0, 0, 0, 0, 0, 0, 0);
    delay(10);
  }

  stopRobot();
}

void moveForward(float distanceCm, int speed = DEFAULT_SPEED) {
  moveStraightDistance(distanceCm, speed, 1);
}

void moveBackward(float distanceCm, int speed = DEFAULT_SPEED) {
  moveStraightDistance(distanceCm, speed, -1);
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
  Serial.print(left ? F("Rotate left") : F("Rotate right"));
  Serial.print(F(" targetPWM="));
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

void rotateLeft90() {
  rotateFor(true, ROTATE_90_MS);
}

void rotateRight90() {
  rotateFor(false, ROTATE_90_MS);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin();
  my_robot.BeginSmorphi_single();
  encoder_begin();
  reset_encoder_ticks();
  stopRobot();

  Serial.println(F("Movement functions ready"));
}

void loop() {
  Serial.println(F("Forward 50 cm"));
  moveForward(50);
  delay(1000);

  Serial.println(F("Rotate left 90"));
  rotateLeft90();
  delay(1000);

  Serial.println(F("Rotate right 90"));
  rotateRight90();
  delay(3000);
}
