#include <Wire.h>

// MPU-6050 registers and calibration settings.
const byte MPU_ADDRESS_1 = 0x68;
const byte MPU_ADDRESS_2 = 0x69;
const byte WHO_AM_I = 0x75;
const byte PWR_MGMT_1 = 0x6B;
const byte GYRO_CONFIG = 0x1B;
const byte GYRO_XOUT_H = 0x43;
const int CALIBRATION_SAMPLES = 500;
const float GYRO_LSB_PER_DEG_PER_SEC = 131.0f; // +/- 250 degrees/s
const unsigned long PRINT_INTERVAL_MS = 100;

byte imuAddress = 0;
float biasX = 0, biasY = 0, biasZ = 0;
float yawDegrees = 0;
unsigned long previousMicros = 0;
unsigned long lastPrintMs = 0;

bool readRegisters(byte address, byte reg, byte *data, byte count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, count) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (byte i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool writeRegister(byte address, byte reg, byte value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readGyro(int16_t &x, int16_t &y, int16_t &z) {
  byte data[6];
  if (!readRegisters(imuAddress, GYRO_XOUT_H, data, sizeof(data))) return false;
  x = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  y = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
  z = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Serial.println(F("I2C scan:"));
  for (byte address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  Device at 0x"));
      if (address < 16) Serial.print('0');
      Serial.println(address, HEX);
    }
  }

  const byte candidates[] = {MPU_ADDRESS_1, MPU_ADDRESS_2};
  for (byte i = 0; i < 2; ++i) {
    byte id;
    byte address = candidates[i];
    Serial.print(F("Checking 0x")); Serial.print(address, HEX);
    if (!readRegisters(address, WHO_AM_I, &id, 1)) {
      Serial.println(F(": no response to WHO_AM_I"));
      continue;
    }
    Serial.print(F(": WHO_AM_I = 0x"));
    if (id < 16) Serial.print('0');
    Serial.println(id, HEX);
    // MPU-6050 WHO_AM_I is 0x68 even when AD0 selects address 0x69.
    if (id == 0x68 && imuAddress == 0) imuAddress = address;
  }
  if (!imuAddress) {
    Serial.println(F("No MPU-6050-compatible WHO_AM_I found; diagnostic stopped."));
    return;
  }
  if (!writeRegister(imuAddress, PWR_MGMT_1, 0x00) ||
      !writeRegister(imuAddress, GYRO_CONFIG, 0x00)) {
    Serial.println(F("IMU initialization failed; diagnostic stopped."));
    imuAddress = 0;
    return;
  }
  delay(100); // Allow the sensor to wake before calibration.
  Serial.println(F("Keep the robot stationary: calibrating gyro..."));
  int32_t sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < CALIBRATION_SAMPLES; ++i) {
    int16_t x, y, z;
    if (!readGyro(x, y, z)) {
      Serial.println(F("Gyro read failed during calibration; diagnostic stopped."));
      imuAddress = 0;
      return;
    }
    sumX += x; sumY += y; sumZ += z;
    delay(3);
  }
  biasX = (float)sumX / CALIBRATION_SAMPLES;
  biasY = (float)sumY / CALIBRATION_SAMPLES;
  biasZ = (float)sumZ / CALIBRATION_SAMPLES;
  previousMicros = micros();
  Serial.println(F("Calibration complete. Gyro X, Y, Z (deg/s); yaw (deg):"));
}

void loop() {
  if (!imuAddress) return;
  int16_t x, y, z;
  if (!readGyro(x, y, z)) {
    Serial.println(F("Gyro read failed; diagnostic stopped."));
    imuAddress = 0;
    return;
  }
  unsigned long now = micros();
  float dt = (unsigned long)(now - previousMicros) / 1000000.0f;
  previousMicros = now;
  float gx = (x - biasX) / GYRO_LSB_PER_DEG_PER_SEC;
  float gy = (y - biasY) / GYRO_LSB_PER_DEG_PER_SEC;
  float gz = (z - biasZ) / GYRO_LSB_PER_DEG_PER_SEC;
  yawDegrees += gz * dt;
  if ((unsigned long)(millis() - lastPrintMs) >= PRINT_INTERVAL_MS) {
    lastPrintMs = millis();
    Serial.print(gx, 2); Serial.print(F(", "));
    Serial.print(gy, 2); Serial.print(F(", "));
    Serial.print(gz, 2); Serial.print(F(", yaw: "));
    Serial.println(yawDegrees, 2);
  }
}
