#include <Arduino.h>
#include "HUSKYLENS.h"

HUSKYLENS huskylens;

bool huskyOk = false;

const int HUSKYLENS_RX = 16;
const int HUSKYLENS_TX = 17;
const int HUSKYLENS_BAUD = 9600;
const int CAMERA_CENTER_X = 160;
const int CAMERA_CENTER_Y = 120;
const int MAX_CAMERA_OBJECTS = 8;
const unsigned long PRINT_MS = 300;

struct CameraObject {
  int id;
  int type;
  int x;
  int y;
  int width;
  int height;
  int offsetX;
  int offsetY;
};

struct CameraView {
  bool connected;
  bool learned;
  int count;
  CameraObject objects[MAX_CAMERA_OBJECTS];
};

CameraObject objectFromResult(const HUSKYLENSResult &result) {
  CameraObject object;
  object.id = result.ID;
  object.type = result.command;
  object.x = result.xCenter;
  object.y = result.yCenter;
  object.width = result.width;
  object.height = result.height;
  object.offsetX = result.xCenter - CAMERA_CENTER_X;
  object.offsetY = result.yCenter - CAMERA_CENTER_Y;
  return object;
}

bool getCameraView(CameraView &view) {
  view.connected = huskyOk;
  view.learned = false;
  view.count = 0;

  if (!huskyOk) {
    return false;
  }

  if (!huskylens.requestBlocks()) {
    return false;
  }

  view.learned = huskylens.isLearned();

  while (huskylens.available() && view.count < MAX_CAMERA_OBJECTS) {
    HUSKYLENSResult result = huskylens.read();
    if (result.command == COMMAND_RETURN_BLOCK) {
      view.objects[view.count] = objectFromResult(result);
      view.count++;
    }
  }

  return true;
}

void printCameraObject(const CameraObject &object) {
  Serial.print(F("Tag ID="));
  Serial.print(object.id);
  Serial.print(F(" x="));
  Serial.print(object.x);
  Serial.print(F(" y="));
  Serial.print(object.y);
  Serial.print(F(" w="));
  Serial.print(object.width);
  Serial.print(F(" h="));
  Serial.print(object.height);
  Serial.print(F(" offsetX="));
  Serial.print(object.offsetX);
  Serial.print(F(" offsetY="));
  Serial.println(object.offsetY);
}

bool beginCamera() {
  Serial2.begin(HUSKYLENS_BAUD, SERIAL_8N1, HUSKYLENS_RX, HUSKYLENS_TX);

  for (int i = 0; i < 5; i++) {
    if (huskylens.begin(Serial2)) {
      huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
      return true;
    }
    delay(200);
  }

  return false;
}

void testCameraView() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint < PRINT_MS) {
    return;
  }
  lastPrint = millis();

  CameraView view;
  if (!getCameraView(view)) {
    Serial.println(view.connected ? F("HuskyLens request failed") : F("HuskyLens not connected"));
    return;
  }

  if (view.count == 0) {
    Serial.println(F("No tag detected"));
    return;
  }

  Serial.print(F("Tags detected="));
  Serial.println(view.count);
  for (int i = 0; i < view.count; i++) {
    printCameraObject(view.objects[i]);
  }
}

void setup() {
  Serial.begin(115200);

  huskyOk = beginCamera();
  Serial.println(huskyOk ? F("HuskyLens connected") : F("HuskyLens skipped"));
  Serial.println(F("Camera test start"));
}

void loop() {
  testCameraView();
  delay(50);
}
