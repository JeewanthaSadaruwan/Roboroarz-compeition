#include <Arduino.h>
#include <Encoder.h>

const unsigned long PRINT_MS = 300;

void printEncoderValues() {
  noInterrupts();
  long m1Ticks = ticks_M1;
  long m2Ticks = ticks_M2;
  long m3Ticks = ticks_M3;
  long m4Ticks = ticks_M4;
  float m1Rps = RPS_M1;
  float m2Rps = RPS_M2;
  float m3Rps = RPS_M3;
  float m4Rps = RPS_M4;
  interrupts();

  Serial.print(F("ticks M1="));
  Serial.print(m1Ticks);
  Serial.print(F(" M2="));
  Serial.print(m2Ticks);
  Serial.print(F(" M3="));
  Serial.print(m3Ticks);
  Serial.print(F(" M4="));
  Serial.print(m4Ticks);

  Serial.print(F("  RPS M1="));
  Serial.print(m1Rps, 2);
  Serial.print(F(" M2="));
  Serial.print(m2Rps, 2);
  Serial.print(F(" M3="));
  Serial.print(m3Rps, 2);
  Serial.print(F(" M4="));
  Serial.println(m4Rps, 2);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  encoder_begin();
  reset_encoder_ticks();

  Serial.println(F("Testing2: encoder reading only"));
}

void loop() {
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    printEncoderValues();
  }
}
