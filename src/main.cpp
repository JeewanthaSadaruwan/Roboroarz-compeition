#include <Arduino.h>
#include <Wire.h>
#include <smorphi_single.h>
#include <Encoder.h>
#include <MPU6050_light.h>
#include "HUSKYLENS.h"

Smorphi_single my_robot;
MPU6050 mpu(Wire);
HUSKYLENS huskylens;
bool imuOk   = false;
bool huskyOk = false;

// ===================== Ultrasonic (common trigger) =====================
// One TRIG drives all three sensors; each has its own ECHO. Echoes are read
// concurrently (single trigger, poll all three edges together).
#define TRIG_ALL    15   // common trigger to all 3 sensors (output)
#define ECHO_FRONT  13
#define ECHO_LEFT   14
#define ECHO_RIGHT  36   // input-only pin (VP) - fine for echo
// HuskyLens is fixed on Serial2: RX=16, TX=17.

// ====================== Reliable forward (heading hold) =================
float TICKS_PER_CM   = 31.0;     // calibrate distance later
float HEADING_KP_IMU = 0.06;     // +w in Move() = turn LEFT (CCW)
const int HEAD_SIGN  = 1;
const float HEADING_KP_ENC = 0.05;
const int   STEER_SIGN     = 1;
const float W_LIMIT        = 1.0;

// ========================= Left wall following =========================
const float TARGET_LEFT = 15.0;  // cm to hold from left wall
const float FRONT_STOP  = 18.0;  // cm; nearer -> rotate right
const float WALL_KP     = 0.03;  // steer per cm of wall error
const int   CRUISE      = 40;    // forward speed 0-100
const int   TURN_SPEED  = 40;    // in-place turn speed
const unsigned long PRINT_MS = 300;  // serial print interval (lower = more frequent)

// Fire the common trigger once, then time all three echoes concurrently.
// Distances returned in cm; 350 = no echo / out of range.
void readAllUltrasonic(float &front, float &left, float &right) {
  digitalWrite(TRIG_ALL, LOW);  delayMicroseconds(3);
  digitalWrite(TRIG_ALL, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_ALL, LOW);

  const unsigned long TIMEOUT = 25000UL;   // us (~4 m)
  unsigned long t0 = micros();
  bool riseF=false, riseL=false, riseR=false;
  bool doneF=false, doneL=false, doneR=false;
  unsigned long sF=0, sL=0, sR=0, dF=0, dL=0, dR=0;

  while ((!doneF || !doneL || !doneR) && (micros() - t0) < TIMEOUT) {
    unsigned long now = micros();
    int f = digitalRead(ECHO_FRONT);
    int l = digitalRead(ECHO_LEFT);
    int r = digitalRead(ECHO_RIGHT);
    if (!doneF) { if (f && !riseF) { riseF=true; sF=now; } else if (!f && riseF) { dF=now-sF; doneF=true; } }
    if (!doneL) { if (l && !riseL) { riseL=true; sL=now; } else if (!l && riseL) { dL=now-sL; doneL=true; } }
    if (!doneR) { if (r && !riseR) { riseR=true; sR=now; } else if (!r && riseR) { dR=now-sR; doneR=true; } }
  }
  front = doneF ? dF / 58.0 : 350.0;
  left  = doneL ? dL / 58.0 : 350.0;
  right = doneR ? dR / 58.0 : 350.0;
}

// Reliable straight forward move. Distance via encoders; heading held by IMU
// gyro (or encoder L/R balance as fallback).
void moveForwardDistance(float distance_cm, int speed) {
  long target = (long)(distance_cm * TICKS_PER_CM);
  reset_encoder_ticks();

  float targetYaw = 0;
  if (imuOk) { mpu.update(); targetYaw = mpu.getAngleZ(); }

  long avg = 0;
  while (avg < target) {
    if (imuOk) mpu.update();
    long l1 = ticks_M1, l4 = ticks_M4;   // left
    long r2 = ticks_M2, r3 = ticks_M3;   // right
    avg = (l1 + r2 + r3 + l4) / 4;

    long remaining = target - avg;
    int  cmdSpeed  = (remaining < target / 4) ? max(speed / 2, 25) : speed;
    float vx = cmdSpeed * (1.1f / 100.0f);

    float w;
    if (imuOk) w = HEAD_SIGN  * HEADING_KP_IMU * (targetYaw - mpu.getAngleZ());
    else       w = STEER_SIGN * HEADING_KP_ENC * (float)((l1 + l4) - (r2 + r3));
    if (w >  W_LIMIT) w =  W_LIMIT;
    if (w < -W_LIMIT) w = -W_LIMIT;

    my_robot.Move(vx, 0, w, 0, 0, 0, 0, 0, 0, 0);
    delay(10);
  }
  my_robot.stopSmorphi_single();
  my_robot.sm_reset_M1();
}

// Left wall follower: hold TARGET_LEFT from the left wall; rotate right at
// inside corners (front blocked). Prints all three sensor values.
void leftWallFollow() {
  static unsigned long lastPrint = 0;
  bool doPrint = (millis() - lastPrint >= PRINT_MS);
  if (doPrint) lastPrint = millis();

  float front, left, right;
  readAllUltrasonic(front, left, right);

  if (doPrint) {
    Serial.print(F("Left=")); Serial.print(left, 1);
    Serial.print(F(" Front=")); Serial.print(front, 1);
    Serial.print(F(" Right=")); Serial.print(right, 1);
  }

  if (front < FRONT_STOP) {
    if (doPrint) Serial.println(F(" cm  -> wall ahead, turn right"));
    my_robot.CenterPivotRight(TURN_SPEED);
    return;
  }

  float err = left - TARGET_LEFT;      // +ve: too far -> steer left toward wall
  if (err >  20) err =  20;
  if (err < -20) err = -20;
  float w = WALL_KP * err;
  if (w >  W_LIMIT) w =  W_LIMIT;
  if (w < -W_LIMIT) w = -W_LIMIT;

  if (doPrint) { Serial.print(F(" cm  w=")); Serial.println(w, 2); }

  float vx = CRUISE * (1.1f / 100.0f);
  my_robot.Move(vx, 0, w, 0, 0, 0, 0, 0, 0, 0);
}

void setup() {
  Serial.begin(115200);
  my_robot.BeginSmorphi_single();
  Wire.begin();
  encoder_begin();

  pinMode(TRIG_ALL,   OUTPUT);
  pinMode(ECHO_FRONT, INPUT);
  pinMode(ECHO_LEFT,  INPUT);
  pinMode(ECHO_RIGHT, INPUT);
  digitalWrite(TRIG_ALL, LOW);

  byte st = mpu.begin();
  if (st == 0) { delay(1000); mpu.calcOffsets(); imuOk = true; }
  Serial.println(imuOk ? F("IMU ready") : F("IMU not found - encoder fallback"));

  // HuskyLens fixed on Serial2 (RX=16, TX=17), non-blocking init.
  Serial2.begin(9600, SERIAL_8N1, 16, 17);
  for (int i = 0; i < 5 && !huskyOk; i++) {
    huskyOk = huskylens.begin(Serial2);
    if (!huskyOk) delay(200);
  }
  Serial.println(huskyOk ? F("HuskyLens connected") : F("HuskyLens skipped"));

  Serial.println(F("Left wall following start"));
}

void loop() {
  leftWallFollow();
  delay(50);
}
