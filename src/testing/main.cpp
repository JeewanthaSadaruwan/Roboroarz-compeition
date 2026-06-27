#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);
bool mpuLightOk = false;

struct ExpectedDevice {
  uint8_t address;
  const __FlashStringHelper *name;
};

const ExpectedDevice EXPECTED_DEVICES[] = {
  {0x20, F("MCP expander 1")},
  {0x21, F("MCP expander 2")},
  {0x22, F("MCP expander 3")},
  {0x23, F("MCP expander 4")},
  {0x60, F("Motor shield 1")},
  {0x61, F("Motor shield 2")},
  {0x62, F("Motor shield 3")},
  {0x63, F("Motor shield 4")},
  {0x68, F("MPU6050 / MPU IMU primary")},
  {0x69, F("MPU6050 / MPU IMU alternate")},
};

bool probeI2C(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t address, uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(address, (uint8_t)1) != 1) {
    return false;
  }

  value = Wire.read();
  return true;
}

void printHexAddress(uint8_t address) {
  Serial.print(F("0x"));
  if (address < 16) {
    Serial.print('0');
  }
  Serial.print(address, HEX);
}

void checkExpectedDevices() {
  Serial.println(F("Expected Smorphi I2C devices:"));

  for (size_t i = 0; i < sizeof(EXPECTED_DEVICES) / sizeof(EXPECTED_DEVICES[0]); i++) {
    bool found = probeI2C(EXPECTED_DEVICES[i].address);

    Serial.print(F("  "));
    printHexAddress(EXPECTED_DEVICES[i].address);
    Serial.print(F("  "));
    Serial.print(EXPECTED_DEVICES[i].name);
    Serial.print(F("  "));
    Serial.println(found ? F("FOUND") : F("MISSING"));
  }
}

void checkMPU() {
  const uint8_t whoAmIRegister = 0x75;
  const uint8_t mpuAddresses[] = {0x68, 0x69};

  Serial.println(F("MPU check:"));
  for (size_t i = 0; i < sizeof(mpuAddresses) / sizeof(mpuAddresses[0]); i++) {
    uint8_t address = mpuAddresses[i];
    uint8_t whoAmI = 0;

    Serial.print(F("  "));
    printHexAddress(address);
    Serial.print(F("  "));

    if (!probeI2C(address)) {
      Serial.println(F("not found"));
      continue;
    }

    if (!readRegister(address, whoAmIRegister, whoAmI)) {
      Serial.println(F("found, but WHO_AM_I read failed"));
      continue;
    }

    Serial.print(F("WHO_AM_I="));
    printHexAddress(whoAmI);

    if (whoAmI == 0x68) {
      Serial.println(F("  MPU6050 likely"));
    } else if (whoAmI == 0x70 || whoAmI == 0x71 || whoAmI == 0x73) {
      Serial.println(F("  MPU9250/MPU6500 style IMU likely"));
    } else {
      Serial.println(F("  unknown MPU-compatible response"));
    }
  }
}

void scanFullBus() {
  int foundCount = 0;

  Serial.println(F("Full I2C bus scan:"));
  for (uint8_t address = 1; address < 127; address++) {
    if (probeI2C(address)) {
      Serial.print(F("  Found device at "));
      printHexAddress(address);
      Serial.println();
      foundCount++;
    }
  }

  if (foundCount == 0) {
    Serial.println(F("  No I2C devices found"));
  } else {
    Serial.print(F("  Total devices found: "));
    Serial.println(foundCount);
  }
}

void runI2CTest() {
  Serial.println();
  Serial.println(F("========== I2C CHECK =========="));
  checkExpectedDevices();
  checkMPU();
  scanFullBus();
  Serial.println(F("========== END CHECK =========="));
}

void printMPU6050LightStatus() {
  Serial.println();
  Serial.println(F("========== MPU6050_light =========="));

  byte status = mpu.begin();
  Serial.print(F("mpu.begin() status = "));
  Serial.println(status);

  if (status == 0) {
    Serial.println(F("MPU6050_light: FOUND"));
    Serial.println(F("Calculating offsets... keep robot still"));
    delay(1000);
    mpu.calcOffsets();
    mpuLightOk = true;
    Serial.println(F("Offsets done"));
  } else {
    Serial.println(F("MPU6050_light: NOT FOUND / INIT FAILED"));
    Serial.println(F("Expected MPU address is usually 0x68 or 0x69"));
    mpuLightOk = false;
  }

  Serial.println(F("========== END MPU CHECK =========="));
}

void printMPU6050LightData() {
  if (!mpuLightOk) {
    Serial.println(F("MPU6050_light data skipped: MPU not initialized"));
    return;
  }

  mpu.update();
  Serial.print(F("MPU angle X="));
  Serial.print(mpu.getAngleX(), 2);
  Serial.print(F(" Y="));
  Serial.print(mpu.getAngleY(), 2);
  Serial.print(F(" Z="));
  Serial.print(mpu.getAngleZ(), 2);
  Serial.print(F(" | acc X="));
  Serial.print(mpu.getAccX(), 2);
  Serial.print(F(" Y="));
  Serial.print(mpu.getAccY(), 2);
  Serial.print(F(" Z="));
  Serial.println(mpu.getAccZ(), 2);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin();
  Wire.setClock(100000);

  Serial.println(F("Testing environment: I2C checker"));
  runI2CTest();
  printMPU6050LightStatus();
}

void loop() {
  delay(5000);
  runI2CTest();
  printMPU6050LightData();
}
