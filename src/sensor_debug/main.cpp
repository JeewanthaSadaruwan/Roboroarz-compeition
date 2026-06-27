#include <Arduino.h>

#define TRIG_ALL    15
#define ECHO_FRONT  13
#define ECHO_LEFT   14
#define ECHO_RIGHT  36

const unsigned long PRINT_MS = 300;
const unsigned long ECHO_TIMEOUT_US = 25000UL;
const unsigned long SENSOR_INIT_MS = 10000;
const unsigned long CALIBRATION_SAMPLE_MS = 100;
const float MAX_VALID_CM = 300.0;

struct SensorStats {
  float sum;
  float minValue;
  float maxValue;
  int count;
};

float frontWallThreshold = 0.0;
float leftWallThreshold = 0.0;
float rightWallThreshold = 0.0;

float readUltrasonicCm(uint8_t echoPin) {
  digitalWrite(TRIG_ALL, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_ALL, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_ALL, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) {
    return 350.0;
  }

  return duration / 58.0;
}

void resetStats(SensorStats &stats) {
  stats.sum = 0.0;
  stats.minValue = 9999.0;
  stats.maxValue = 0.0;
  stats.count = 0;
}

void addSample(SensorStats &stats, float value) {
  if (value <= 0.0 || value >= MAX_VALID_CM) {
    return;
  }

  stats.sum += value;
  if (value < stats.minValue) {
    stats.minValue = value;
  }
  if (value > stats.maxValue) {
    stats.maxValue = value;
  }
  stats.count++;
}

float averageOf(const SensorStats &stats) {
  if (stats.count == 0) {
    return 0.0;
  }
  return stats.sum / stats.count;
}

float thresholdFrom(const SensorStats &stats) {
  if (stats.count == 0) {
    return 0.0;
  }

  // A little margin above the observed wall distance.
  return averageOf(stats) + 3.0;
}

void printStats(const __FlashStringHelper *name, const SensorStats &stats, float threshold) {
  Serial.print(name);
  Serial.print(F(" samples="));
  Serial.print(stats.count);

  if (stats.count == 0) {
    Serial.println(F("  no valid data"));
    return;
  }

  Serial.print(F(" avg="));
  Serial.print(averageOf(stats), 1);
  Serial.print(F(" cm  min="));
  Serial.print(stats.minValue, 1);
  Serial.print(F(" cm  max="));
  Serial.print(stats.maxValue, 1);
  Serial.print(F(" cm  threshold="));
  Serial.print(threshold, 1);
  Serial.println(F(" cm"));
}

void initializeSensors() {
  SensorStats frontStats;
  SensorStats leftStats;
  SensorStats rightStats;
  resetStats(frontStats);
  resetStats(leftStats);
  resetStats(rightStats);

  Serial.println(F("Sensor initialization start"));
  Serial.println(F("Keep robot still for 10 seconds..."));

  unsigned long startedAt = millis();
  unsigned long lastProgress = 0;

  while (millis() - startedAt < SENSOR_INIT_MS) {
    float front = readUltrasonicCm(ECHO_FRONT);
    delay(20);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(20);
    float right = readUltrasonicCm(ECHO_RIGHT);

    addSample(frontStats, front);
    addSample(leftStats, left);
    addSample(rightStats, right);

    if (millis() - lastProgress >= 1000) {
      lastProgress = millis();
      Serial.print(F("Calibrating... "));
      Serial.print((millis() - startedAt) / 1000);
      Serial.println(F("s"));
    }

    delay(CALIBRATION_SAMPLE_MS);
  }

  frontWallThreshold = thresholdFrom(frontStats);
  leftWallThreshold = thresholdFrom(leftStats);
  rightWallThreshold = thresholdFrom(rightStats);

  Serial.println();
  Serial.println(F("Sensor initialization complete"));
  printStats(F("Front"), frontStats, frontWallThreshold);
  printStats(F("Left "), leftStats, leftWallThreshold);
  printStats(F("Right"), rightStats, rightWallThreshold);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(TRIG_ALL, OUTPUT);
  pinMode(ECHO_FRONT, INPUT);
  pinMode(ECHO_LEFT, INPUT);
  pinMode(ECHO_RIGHT, INPUT);
  digitalWrite(TRIG_ALL, LOW);

  Serial.println(F("Sensor debug: ultrasonic values"));
  Serial.println(F("Pins: TRIG=15 FRONT=13 LEFT=14 RIGHT=36"));
  initializeSensors();
}

void loop() {
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();

    float front = readUltrasonicCm(ECHO_FRONT);
    delay(20);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(20);
    float right = readUltrasonicCm(ECHO_RIGHT);

    Serial.print(F("Front="));
    Serial.print(front, 1);
    Serial.print(F(" cm  Left="));
    Serial.print(left, 1);
    Serial.print(F(" cm  Right="));
    Serial.print(right, 1);
    Serial.print(F(" cm  thresholds F="));
    Serial.print(frontWallThreshold, 1);
    Serial.print(F(" L="));
    Serial.print(leftWallThreshold, 1);
    Serial.print(F(" R="));
    Serial.print(rightWallThreshold, 1);
    Serial.println(F(" cm"));
  }
}
