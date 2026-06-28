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

const float TEST_DISTANCE_CM = 13.0;
const float TICKS_PER_CM = 31.0;
const int FORWARD_SPEED = 30;
const int MIN_DISTANCE_SPEED = 25;
const float HEADING_KP_ENC = 0.05;
const float W_LIMIT = 1.0;
const float SAFE_FRONT_STOP_CM = 10.0;
const int ULTRASONIC_FILTER_SAMPLES = 5;
const unsigned long ULTRASONIC_SAMPLE_DELAY_MS = 10;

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

void printDistances(const __FlashStringHelper *prefix, float front, float left, float right) {
  Serial.print(prefix);
  Serial.print(F(" front="));
  Serial.print(front, 1);
  Serial.print(F(" left="));
  Serial.print(left, 1);
  Serial.print(F(" right="));
  Serial.println(right, 1);
}

bool frontSafetyStop(float front) {
  return front > 0.0 && front < SAFE_FRONT_STOP_CM;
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

    if (frontSafetyStop(front)) {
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

  Serial.println(F("Movement2: encoder distance test ready"));
}

void loop() {
  // Serial.println(F("Test: move forward 30 cm"));
  // moveForwardDistanceCm(TEST_DISTANCE_CM);
  // delay(3000);

  Serial.println(F("Test: rotate left 90"));
  rotateLeft90Encoder();
  delay(2000);
  //
  // Serial.println(F("Test: rotate right 90"));
  // rotateRight90Encoder();
  // delay(2000);

  // Serial.println(F("Test: rotate 180 right"));
  // rotate180Encoder();
  // delay(4000);
}
