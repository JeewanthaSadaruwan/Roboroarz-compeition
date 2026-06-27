#include <Arduino.h>

#define TRIG_ALL    15
#define ECHO_FRONT  13
#define ECHO_LEFT   14
#define ECHO_RIGHT  36

const unsigned long RECORD_MS = 10000;
const unsigned long SAMPLE_MS = 100;
const unsigned long ECHO_TIMEOUT_US = 25000UL;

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

void printUltrasonicValues(unsigned long elapsed, float front, float left, float right) {
  Serial.print(F("Time="));
  Serial.print(elapsed);
  Serial.print(F(" ms  Front="));
  Serial.print(front, 1);
  Serial.print(F(" cm  Left="));
  Serial.print(left, 1);
  Serial.print(F(" cm  Right="));
  Serial.print(right, 1);
  Serial.println(F(" cm"));
}

void recordInitialUltrasonicValues() {
  Serial.println(F("Recording ultrasonic values for 10 seconds"));
  Serial.println(F("Each line shows: Time, Front sensor, Left sensor, Right sensor"));

  unsigned long startedAt = millis();
  while (millis() - startedAt < RECORD_MS) {
    unsigned long elapsed = millis() - startedAt;

    float front = readUltrasonicCm(ECHO_FRONT);
    delay(20);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(20);
    float right = readUltrasonicCm(ECHO_RIGHT);

    printUltrasonicValues(elapsed, front, left, right);
    delay(SAMPLE_MS);
  }

  Serial.println(F("Ultrasonic recording complete"));
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(TRIG_ALL, OUTPUT);
  pinMode(ECHO_FRONT, INPUT);
  pinMode(ECHO_LEFT, INPUT);
  pinMode(ECHO_RIGHT, INPUT);
  digitalWrite(TRIG_ALL, LOW);

  Serial.println(F("Testing5: ultrasonic initial value serial monitor"));
  Serial.println(F("Pins: TRIG=15 FRONT=13 LEFT=14 RIGHT=36"));

  recordInitialUltrasonicValues();
}

void loop() {
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();

    float front = readUltrasonicCm(ECHO_FRONT);
    delay(20);
    float left = readUltrasonicCm(ECHO_LEFT);
    delay(20);
    float right = readUltrasonicCm(ECHO_RIGHT);

    printUltrasonicValues(millis(), front, left, right);
  }
}
