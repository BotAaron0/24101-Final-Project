// version 6
#include <Servo.h>
#include <NewPing.h>
#include <Wire.h>
#include <math.h>
#include "forward_estimate.h"

struct DriveHeadingHold {
  float targetYaw;
  float integralPwm;
  unsigned long lastUs;
};

// Tune these values on the actual robot, starting with low speeds.
const float DISTANCE_KP = 8.0f;          // PWM per cm of remaining distance
const float DISTANCE_KD = 1.0f;          // PWM per cm/s of error change
const float DRIVE_DISTANCE_KI = 2.0f;
const float DRIVE_HEADING_KP = 5.3f;
const float DRIVE_HEADING_KI = 0.0f;
const float DRIVE_HEADING_KD = 0.35f;
const int DRIVE_HEADING_MAX_TRIM = 30;
const float DRIVE_HEADING_ABORT_DEG = 12.0f;
// The straight-drive log showed positive trim increasing positive yaw.
const int DRIVE_STEERING_SIGN = 1;
const float DRIVE_TOLERANCE_CM = 0.25f;
const float DRIVE_OVERSHOOT_LIMIT_CM = 6.0f;
const float DRIVE_FINE_ZONE_CM = 1.4f;
const int DRIVE_APPROACH_PWM = 55;
const int DRIVE_NUDGE_PWM = 55; // Starting friction compensation in the fine zone.
const int DRIVE_NUDGE_MAX_PWM = 70;
const int DRIVE_FINE_MAX_TRIM = 8;
const unsigned long DRIVE_NUDGE_MIN_MS = 25;
const unsigned long DRIVE_NUDGE_MAX_MS = 65;
const unsigned long DRIVE_NUDGE_REST_MS = 220;
const float DRIVE_SONAR_SCALE = 0.94f; // Only adjust from a tape-measure comparison.
const unsigned long DRIVE_TIMEOUT_MS = 15000;
const unsigned long REAR_REFERENCE_TIMEOUT_MS = 3000;
const unsigned long REAR_REFERENCE_SAMPLE_GAP_MS = 300;
const unsigned long DRIVE_SETTLE_MS = 150;
const int DEFAULT_DRIVE_PWM = 105;
const float STARTUP_DRIVE_CM = 30.48f;
const bool RUN_TURN_AFTER_DRIVE = true;
// Log both estimates first. Enable after checking the forward axis on this chassis.
const bool USE_FUSED_DISTANCE_CONTROL = false;
const bool FORWARD_ACCEL_USES_Y = false; // If true, Y is forward and X is sideways.
const int FORWARD_ACCEL_SIGN = 1;
const float ACCEL_CM_S2_PER_COUNT = 980.665f / 16384.0f;
const int MIN_MOTOR_PWM = 20;            // Minimum PWM that reliably moves the robot
const float DISTANCE_TOLERANCE_CM = 1.0f;
const float ANGLE_TOLERANCE_DEG = 0.5f;
const unsigned long TURN_TIMEOUT_MS = 15000;
const unsigned long MOVEMENT_TIMEOUT_MS = 10000;
const unsigned long SONAR_INTERVAL_MS = 60; // Global spacing, including between sensors
const int MAX_INVALID_READINGS = 3;
const unsigned int SONAR_MAX_DISTANCE_CM = 200;
// Gyro tuning: Z must be vertical. Set sign so counterclockwise gives +yaw.
const int GYRO_YAW_SIGN = 1;
const float GYRO_YAW_SCALE = 1.0f;
const float GYRO_DEADBAND_DPS = 0.8f; // Suppresses small residual bias/noise
const float GYRO_FILTER_TAU_S = 0.04f; // Low-pass time constant, seconds
const float TURN_KP = 6.0f;              // PWM per degree of remaining turn
const float TURN_KI = 0.0f;
const float TURN_KD = 0.5f;              // Damping from the measured yaw rate
const float TURN_INTEGRAL_LIMIT = 25.0f; // Maximum integral contribution in PWM
const unsigned long TURN_SETTLE_MS = 150;
const float TURN_FINE_ZONE_DEG = 2.5f;
const int TURN_APPROACH_PWM = 55;
const int TURN_NUDGE_PWM = 55;
const int TURN_NUDGE_MAX_PWM = 70;
const unsigned long TURN_NUDGE_MIN_MS = 25;
const unsigned long TURN_NUDGE_MAX_MS = 60;
const unsigned long TURN_NUDGE_REST_MS = 180;
const unsigned long TURN_BOOST_INTERVAL_MS = 120;
const unsigned long TURN_LOG_MS = 200;
const int TURN_PWM_BOOST_STEP = 14;
const float TURN_SETTLED_RATE_DPS = 4.0f;
const float TURN_WRONG_WAY_DEG = 3.0f;
const float TURN_OVERSHOOT_LIMIT_DEG = 12.0f;
const float STARTUP_TURN_DEGREES = 90.0f;
const unsigned long STARTUP_TURN_WAIT_MS = 2000;
const unsigned long DRIVE_TO_TURN_WAIT_MS = 5000;
const int DEFAULT_TURN_PWM = 140;
// The bench test measured negative yaw with the original output polarity.
const int TURN_OUTPUT_SIGN = -1;
const int GYRO_CALIBRATION_SAMPLES = 500;
const int GYRO_MAX_CALIBRATION_SPREAD = 400; // Raw counts; reject movement
const unsigned long GYRO_MAX_SAMPLE_GAP_US = 200000;

// The shield pairs M1/M4 on the left and M2/M3 on the right.
const int LEFT_MOTORS = 6;
const int RIGHT_MOTORS = 5;
const int LEFT_MOTOR_DIR = 7;
const int RIGHT_MOTOR_DIR = 8;
const int MOTOR_OUTPUT = 3;
// D1 is the UART TX pin for the second Arduino (see winchmotor.ino).
const int BACK_TRIGGER = 13;
const int BACK_ECHO = 12;
const int Servo1 = 10;
const int Servo2 = 11;
const unsigned long DEMO_SENSOR_MS = 6000;
const int DEMO_MIN_PWM = 80;
const int DEMO_MAX_PWM = 180;
const int DEMO_SONAR_FULL_SPEED_CM = 10;
const float DEMO_HEADING_FULL_SPEED_DEG = 20.0f;
const long DEMO_ACCEL_FULL_SPEED_RAW = 4096; // 0.25 g at the +/-2 g setting.
const unsigned long DEMO_LOG_MS = 500;

NewPing backSonar(BACK_TRIGGER, BACK_ECHO, SONAR_MAX_DISTANCE_CM);
Servo liftServo;

void beginWinchMotor();
void winchMotorForward();
void winchMotorBackward();
void winchMotorStop();
void updateWinchMotor();

// Gyro yaw is relative to startup; it is not an absolute heading or X/Y position.
byte imuAddress = 0;
bool imuReady = false;
float gyroBiasZ = 0;
float yawDegrees = 0;
float filteredYawRate = 0;
unsigned long lastGyroUs = 0;

bool imuRead(byte reg, byte *data, byte count) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddress, count) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (byte i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool imuWrite(byte reg, byte value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readGyroZ(int16_t &z) {
  byte data[2];
  if (!imuRead(0x47, data, 2)) return false;
  z = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  return true;
}

bool readAccelXY(int16_t &x, int16_t &y) {
  byte data[4];
  if (!imuRead(0x3B, data, sizeof(data))) return false;
  x = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  y = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
  return true;
}

// Call only with the robot stationary. Failure leaves gyro turns disabled.
bool calibrateGyro() {
  imuReady = false;
  int32_t sum = 0;
  int16_t lowest = 32767, highest = -32768;
  for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; ++i) {
    int16_t z;
    if (!readGyroZ(z)) return false;
    sum += z;
    if (z < lowest) lowest = z;
    if (z > highest) highest = z;
    delay(3);
  }
  if ((int32_t)highest - lowest > GYRO_MAX_CALIBRATION_SPREAD) return false;
  gyroBiasZ = (float)sum / GYRO_CALIBRATION_SAMPLES;
  filteredYawRate = 0;
  lastGyroUs = micros();
  imuReady = true;
  return true;
}

bool beginImu() {
  Wire.begin();
  // A stuck I2C bus must not leave the motors running indefinitely.
  Wire.setWireTimeout(25000, true);
  const byte candidates[] = {0x68, 0x69};
  for (byte i = 0; i < 2; ++i) {
    imuAddress = candidates[i];
    byte id;
    if (imuRead(0x75, &id, 1) && id == 0x68) {
      if (!imuWrite(0x6B, 0x00) || !imuWrite(0x1B, 0x00) ||
          !imuWrite(0x1C, 0x00) || !imuWrite(0x1A, 0x03)) break;
      // Gyro: +/-250 dps. Accelerometer: +/-2 g. Hardware low-pass enabled.
      delay(100);
      return calibrateGyro();
    }
  }
  imuAddress = 0;
  return false;
}

// Call frequently in loop() and inside blocking movement functions.
// Returns false and invalidates the IMU on failed/stale samples.
bool updateImu() {
  if (!imuReady) return false;
  int16_t raw;
  if (!readGyroZ(raw)) { imuReady = false; return false; }
  unsigned long now = micros();
  unsigned long elapsed = now - lastGyroUs;
  lastGyroUs = now;
  if (elapsed > GYRO_MAX_SAMPLE_GAP_US) { imuReady = false; return false; }
  if (elapsed == 0) return true;
  float dt = elapsed / 1000000.0f;
  float rate = GYRO_YAW_SIGN * GYRO_YAW_SCALE * (raw - gyroBiasZ) / 131.0f;
  if (fabs(rate) < GYRO_DEADBAND_DPS) rate = 0;
  float alpha = dt / (GYRO_FILTER_TAU_S + dt);
  filteredYawRate += alpha * (rate - filteredYawRate);
  yawDegrees += filteredYawRate * dt;
  return true;
}

// Assumes HIGH means forward for both motors and HIGH enables the driver.
void stopMotors() {
  analogWrite(LEFT_MOTORS, 0);
  analogWrite(RIGHT_MOTORS, 0);
  digitalWrite(MOTOR_OUTPUT, LOW);
}

void driveMotors(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  digitalWrite(LEFT_MOTOR_DIR, left >= 0 ? HIGH : LOW);
  digitalWrite(RIGHT_MOTOR_DIR, right >= 0 ? HIGH : LOW);
  analogWrite(LEFT_MOTORS, abs(left));
  analogWrite(RIGHT_MOTORS, abs(right));
  digitalWrite(MOTOR_OUTPUT, (left || right) ? HIGH : LOW);
}

int limitedPwm(float demand, int maxSpeed) {
  int cap = constrain(maxSpeed, 0, 255);
  if (cap == 0) return 0;
  int minimum = constrain(MIN_MOTOR_PWM, 0, cap);
  return (int)constrain(demand, (float)minimum, (float)cap);
}

float angularPidOutput(float error, float dt, float cap, float kp, float ki, float kd,
                       float &integralPwm) {
  const float pd = kp * error - kd * filteredYawRate;
  const float demand = pd + integralPwm;
  if ((demand < cap || error < 0) && (demand > -cap || error > 0)) {
    integralPwm = constrain(integralPwm + ki * error * dt,
                            -TURN_INTEGRAL_LIMIT, TURN_INTEGRAL_LIMIT);
  }
  return pd + integralPwm;
}

int driveHoldingHeading(int basePwm, int pwmCap, DriveHeadingHold &heading, int maxTrim);

int driveHoldingHeading(int basePwm, int pwmCap, DriveHeadingHold &heading, int maxTrim) {
  const unsigned long nowUs = micros();
  const float dt = (nowUs - heading.lastUs) / 1000000.0f;
  heading.lastUs = nowUs;
  if (basePwm == 0) {
    heading.integralPwm = 0.0f;
    stopMotors();
    return 0;
  }

  const int trimCap = min(maxTrim, abs(basePwm) / 2);
  const float correction = angularPidOutput(heading.targetYaw - yawDegrees, dt,
                                             trimCap, DRIVE_HEADING_KP, DRIVE_HEADING_KI,
                                             DRIVE_HEADING_KD, heading.integralPwm);
  const int trim = DRIVE_STEERING_SIGN * (int)constrain(correction, -(float)trimCap, (float)trimCap);
  const int low = basePwm < 0 ? -pwmCap : 0;
  const int high = basePwm < 0 ? 0 : pwmCap;
  driveMotors(constrain(basePwm - trim, low, high), constrain(basePwm + trim, low, high));
  return trim;
}

// Keep consecutive sonar pings spaced apart.
unsigned long lastPingMs = 0;
bool hasPinged = false;
// True only when the most recent movement reaches its target.
bool movementSucceeded = false;
bool forwardDriveTimedOut = false;

void moveDistance(NewPing &sonar, float target, int maxSpeed,
                  int driveDirection, bool distanceIncreases) {
  stopMotors();
  movementSucceeded = false;
  if (!isfinite(target) || target <= 0 || target > SONAR_MAX_DISTANCE_CM ||
      maxSpeed <= 0 || MOVEMENT_TIMEOUT_MS == 0) return;
  if (!updateImu()) return;

  const int pwmCap = constrain(maxSpeed, 1, 255);
  DriveHeadingHold heading = {yawDegrees, 0.0f, micros()};
  int basePwm = 0;
  unsigned long start = millis();
  unsigned long previousSampleMs = 0;
  float previousError = 0;
  bool havePreviousError = false;
  bool haveInitialDistance = false;
  int invalidReadings = 0;

  while ((unsigned long)(millis() - start) < MOVEMENT_TIMEOUT_MS) {
    updateWinchMotor();
    if (!updateImu() || fabs(heading.targetYaw - yawDegrees) > DRIVE_HEADING_ABORT_DEG) break;
    unsigned long now = millis();
    if (hasPinged && (unsigned long)(now - lastPingMs) < SONAR_INTERVAL_MS) {
      driveHoldingHeading(basePwm, pwmCap, heading, DRIVE_HEADING_MAX_TRIM);
      delay(10);
      continue;
    }
    lastPingMs = now;
    hasPinged = true;
    unsigned int distance = sonar.ping_cm();
    now = millis();
    if ((unsigned long)(now - start) >= MOVEMENT_TIMEOUT_MS) break;
    if (distance == 0) {
      basePwm = 0;
      driveHoldingHeading(basePwm, pwmCap, heading, DRIVE_HEADING_MAX_TRIM);
      havePreviousError = false; // Do not differentiate across missing samples.
      if (++invalidReadings >= MAX_INVALID_READINGS) break;
      continue;
    }
    invalidReadings = 0;
    float error = distanceIncreases ? target - distance : distance - target;
    // A target behind the starting point cannot be reached in this direction.
    if (!haveInitialDistance) {
      haveInitialDistance = true;
      if (error < -DISTANCE_TOLERANCE_CM) break; // Target is in the wrong direction.
    }
    if (error <= DISTANCE_TOLERANCE_CM) {
      movementSucceeded = true;
      break; // Includes crossing the target.
    }

    float derivative = 0;
    if (havePreviousError) {
      float dt = (unsigned long)(now - previousSampleMs) / 1000.0f;
      if (dt > 0) derivative = (error - previousError) / dt;
    }
    previousError = error;
    previousSampleMs = now;
    havePreviousError = true;
    basePwm = driveDirection * limitedPwm(DISTANCE_KP * error + DISTANCE_KD * derivative, pwmCap);
    driveHoldingHeading(basePwm, pwmCap, heading, DRIVE_HEADING_MAX_TRIM);
    delay(10);
  }
  stopMotors();
}

void forwardBack(float targetDistance, int maxSpeed) {
  moveDistance(backSonar, targetDistance, maxSpeed, 1, true);
}
void backwardBack(float targetDistance, int maxSpeed) {
  moveDistance(backSonar, targetDistance, maxSpeed, -1, false);
}

// Drive away from a flat rear reference. Measure travel from the first three echoes.
bool moveForwardCm(float distanceCm, int maxSpeed) {
  stopMotors();
  movementSucceeded = false;
  forwardDriveTimedOut = false;
  if (!isfinite(distanceCm) || distanceCm < 0 || maxSpeed <= 0 || !imuReady) return false;
  if (distanceCm == 0) {
    movementSucceeded = true;
    return true;
  }

  const int pwmCap = constrain(maxSpeed, 1, 255);
  const float toleranceCm = DRIVE_TOLERANCE_CM;
  const unsigned long startedMs = millis();
  unsigned long driveStartedMs = startedMs;
  float samples[3];
  byte sampleCount = 0;
  float travelSamples[3] = {0.0f, 0.0f, 0.0f};
  byte travelSampleIndex = 0;
  bool sawReferenceEcho = false;
  int invalidReadings = 0;
  float startDistance = 0.0f;
  DriveHeadingHold heading = {yawDegrees, 0.0f, micros()};
  float traveled = 0.0f;
  float bestError = distanceCm;
  float speedCmS = 0.0f;
  float integralPwm = 0.0f;
  int basePwm = 0;
  bool finePositioning = false;
  unsigned long nudgeStartedMs = 0;
  unsigned long nudgeWidthMs = 0;
  unsigned long nudgeLimitMs = DRIVE_NUDGE_MAX_MS;
  int lastNudgeDirection = 0;
  unsigned long restStartedMs = 0;
  unsigned long lastSampleMs = startedMs;
  unsigned long lastProgressMs = startedMs;
  unsigned long lastLogMs = startedMs - TURN_LOG_MS;
  unsigned long settledSinceMs = 0;
  bool settling = false;
  ForwardEstimate estimate;
  int32_t accelSumX = 0;
  int32_t accelSumY = 0;
  unsigned int accelSampleCount = 0;
  float accelBiasX = 0.0f;
  float accelBiasY = 0.0f;
  float forwardAccel = 0.0f;
  float lateralAccel = 0.0f;
  unsigned long lastAccelUs = micros();
  byte rejectedEstimates = 0;
  bool estimatorHealthy = false;
  bool latestEstimateAccepted = false;
  const __FlashStringHelper *failure = F("Drive stopped after 15 seconds.");

  while (true) {
    updateWinchMotor();
    const int key = Serial.read();
    if (key == 'x' || key == 'X') { failure = F("Drive canceled."); break; }
    if (!updateImu()) { failure = F("Drive stopped: IMU readings lost."); break; }
    unsigned long now = millis();
    if (startDistance == 0.0f && now - startedMs >= REAR_REFERENCE_TIMEOUT_MS) {
      failure = sawReferenceEcho ? F("Drive stopped: rear echoes were not stable.")
                                 : F("Drive stopped: no rear sonar echo in 3 seconds.");
      break;
    }
    if (startDistance > 0.0f && now - driveStartedMs >= DRIVE_TIMEOUT_MS) {
      forwardDriveTimedOut = true;
      break;
    }
    if (finePositioning && basePwm != 0 && now - nudgeStartedMs >= nudgeWidthMs) {
      basePwm = 0;
      stopMotors();
      restStartedMs = now;
    }

    int16_t accelX;
    int16_t accelY;
    const bool accelRead = readAccelXY(accelX, accelY);
    const unsigned long accelUs = micros();
    const float accelDt = (accelUs - lastAccelUs) / 1000000.0f;
    lastAccelUs = accelUs;
    if (startDistance == 0.0f) {
      if (accelRead) {
        accelSumX += accelX;
        accelSumY += accelY;
        ++accelSampleCount;
      }
    } else if (accelRead && accelSampleCount >= 8) {
      const float x = (accelX - accelBiasX) * ACCEL_CM_S2_PER_COUNT;
      const float y = (accelY - accelBiasY) * ACCEL_CM_S2_PER_COUNT;
      forwardAccel = FORWARD_ACCEL_SIGN * (FORWARD_ACCEL_USES_Y ? y : x);
      lateralAccel = FORWARD_ACCEL_USES_Y ? x : y;
      if (estimatorHealthy && accelDt <= 0.10f) {
        estimate.predict(constrain(forwardAccel, -250.0f, 250.0f), accelDt);
      } else {
        estimatorHealthy = false;
      }
    } else {
      estimatorHealthy = false;
    }

    if (!hasPinged || now - lastPingMs >= SONAR_INTERVAL_MS) {
      hasPinged = true;
      lastPingMs = now;
      const unsigned int echoUs = backSonar.ping();
      now = millis();
      const float rangeCm = echoUs / (float)US_ROUNDTRIP_CM;
      if (startDistance == 0.0f) {
        if (now - lastSampleMs > REAR_REFERENCE_SAMPLE_GAP_MS) sampleCount = 0;
        if (echoUs != 0) {
          sawReferenceEcho = true;
          lastSampleMs = now;
          samples[sampleCount++] = rangeCm;
          if (sampleCount == 3) {
            const float low = min(samples[0], min(samples[1], samples[2]));
            const float high = max(samples[0], max(samples[1], samples[2]));
            if (high - low <= 3.0f) {
              startDistance = samples[0] + samples[1] + samples[2] - low - high;
              if (startDistance + (distanceCm + toleranceCm) / DRIVE_SONAR_SCALE > SONAR_MAX_DISTANCE_CM) {
                failure = F("Drive stopped: target is beyond rear sonar range.");
                break;
              }
              heading = {yawDegrees, 0.0f, micros()};
              driveStartedMs = now;
              lastProgressMs = now;
              estimatorHealthy = accelSampleCount >= 8;
              if (estimatorHealthy) {
                accelBiasX = accelSumX / (float)accelSampleCount;
                accelBiasY = accelSumY / (float)accelSampleCount;
                lastAccelUs = micros();
              } else {
                Serial.println(F("No accel baseline. Using sonar PID."));
              }
              Serial.print(F("Rear reference (cm): "));
              Serial.println(startDistance, 1);
            } else {
              samples[0] = samples[1];
              samples[1] = samples[2];
              sampleCount = 2;
            }
          }
        }
        if (startDistance == 0.0f && now - lastLogMs >= TURN_LOG_MS && Serial.availableForWrite() >= 58) {
          lastLogMs = now;
          if (echoUs == 0) Serial.println(F("Waiting for rear sonar: no echo."));
          else {
            Serial.print(F("Waiting for stable rear range (cm): "));
            Serial.println(rangeCm, 1);
          }
        }
        delay(10);
        continue;
      }

      if (echoUs == 0) {
        if (finePositioning && basePwm != 0) restStartedMs = now;
        basePwm = 0;
        latestEstimateAccepted = false;
        driveHoldingHeading(basePwm, pwmCap, heading, DRIVE_HEADING_MAX_TRIM);
        integralPwm = 0.0f;
        settling = false;
        if (++invalidReadings >= MAX_INVALID_READINGS) {
          failure = F("Drive stopped: rear sonar lost the reference.");
          break;
        }
        delay(10);
        continue;
      }

      const float dt = (now - lastSampleMs) / 1000.0f;
      const float sonarTravel = (rangeCm - startDistance) * DRIVE_SONAR_SCALE;
      travelSamples[travelSampleIndex] = sonarTravel;
      travelSampleIndex = (travelSampleIndex + 1) % 3;
      const float travelLow = min(travelSamples[0], min(travelSamples[1], travelSamples[2]));
      const float travelHigh = max(travelSamples[0], max(travelSamples[1], travelSamples[2]));
      const float newTravel = travelSamples[0] + travelSamples[1] + travelSamples[2] - travelLow - travelHigh;
      if (invalidReadings == 0 && dt > 0.0f) {
        speedCmS += 0.45f * ((newTravel - traveled) / dt - speedCmS);
      } else {
        speedCmS = 0.0f;
      }
      traveled = newTravel;
      if (estimatorHealthy) {
        latestEstimateAccepted = estimate.observe(sonarTravel);
        rejectedEstimates = latestEstimateAccepted ? 0 : rejectedEstimates + 1;
        if (rejectedEstimates >= 3) {
          estimatorHealthy = false;
          Serial.println(F("Filter disagreed with sonar. Using sonar PID."));
        }
      }
      lastSampleMs = now;
      invalidReadings = 0;
      const float error = distanceCm - traveled;
      const float errorMagnitude = fabs(error);
      if (errorMagnitude <= bestError - 0.15f) {
        bestError = errorMagnitude;
        lastProgressMs = now;
      }
      if (error < -DRIVE_OVERSHOOT_LIMIT_CM) {
        failure = F("Drive stopped: overshoot limit or rear echo jumped.");
        break;
      }
      const bool stalledNearGoal = error <= 4.0f && now - lastProgressMs >= 500;
      if (!finePositioning && (error <= DRIVE_FINE_ZONE_CM || stalledNearGoal)) {
        finePositioning = true;
        basePwm = 0;
        stopMotors();
        restStartedMs = now;
        lastProgressMs = now;
        integralPwm = 0.0f;
        Serial.println(F("Drive fine approach."));
      }
      if (errorMagnitude <= toleranceCm) {
        if (basePwm != 0) restStartedMs = now;
        basePwm = 0;
        integralPwm = 0.0f;
        if (now - restStartedMs < DRIVE_NUDGE_REST_MS || fabs(speedCmS) > 4.0f) {
          settling = false;
        } else if (!settling) {
          settling = true;
          settledSinceMs = now;
        } else if (now - settledSinceMs >= DRIVE_SETTLE_MS) {
          movementSucceeded = true;
          break;
        }
      } else if (finePositioning) {
        settling = false;
        if (basePwm == 0 && now - restStartedMs >= DRIVE_NUDGE_REST_MS && fabs(speedCmS) <= 4.0f) {
          const int sign = error > 0.0f ? 1 : -1;
          if (lastNudgeDirection != 0 && lastNudgeDirection != sign) {
            nudgeLimitMs = max(DRIVE_NUDGE_MIN_MS, nudgeLimitMs / 2);
            lastProgressMs = now;
          }
          lastNudgeDirection = sign;
          const int boost = (int)((now - lastProgressMs) / 350) * 5;
          const int nudgePwm = min(pwmCap, min(DRIVE_NUDGE_MAX_PWM, DRIVE_NUDGE_PWM + boost));
          nudgeWidthMs = (unsigned long)constrain(25.0f + 20.0f * (errorMagnitude - toleranceCm),
                                                (float)DRIVE_NUDGE_MIN_MS, (float)nudgeLimitMs);
          basePwm = sign * nudgePwm;
          nudgeStartedMs = now;
        }
      } else {
        settling = false;
        const unsigned long stalledMs = now - lastProgressMs;
        const bool useEstimate = USE_FUSED_DISTANCE_CONTROL && estimatorHealthy && latestEstimateAccepted;
        const float controlError = useEstimate ? max(0.0f, distanceCm -
                                   constrain(estimate.position, traveled - 2.0f, traveled + 2.0f))
                                               : error;
        const float controlSpeed = useEstimate ? constrain(estimate.velocity,
                                   speedCmS - 20.0f, speedCmS + 20.0f) : speedCmS;
        const float pd = DISTANCE_KP * controlError - DISTANCE_KD * controlSpeed;
        const int approachCap = (int)min((float)pwmCap, DRIVE_APPROACH_PWM + 7.0f * (error - DRIVE_FINE_ZONE_CM));
        if (pd + integralPwm < approachCap) {
          integralPwm = min(20.0f, integralPwm + DRIVE_DISTANCE_KI * controlError * dt);
        }
        const int floorPwm = min(approachCap, MIN_MOTOR_PWM + (int)(stalledMs / 180) * 12);
        const float demand = pd + integralPwm;
        basePwm = (demand > 0 || stalledMs >= 180)
                    ? (int)constrain(demand, (float)floorPwm, (float)approachCap) : 0;
      }
    }

    const float headingError = heading.targetYaw - yawDegrees;
    if (startDistance > 0.0f && fabs(headingError) > DRIVE_HEADING_ABORT_DEG) {
      failure = F("Drive stopped: heading moved too far from reference.");
      break;
    }
    const int trim = driveHoldingHeading(basePwm, pwmCap, heading,
                                         finePositioning ? DRIVE_FINE_MAX_TRIM : DRIVE_HEADING_MAX_TRIM);
    if (startDistance > 0.0f && now - lastLogMs >= TURN_LOG_MS && Serial.availableForWrite() >= 60) {
      lastLogMs = now;
      Serial.print(F("S="));
      Serial.print(traveled, 2);
      Serial.print(F(" KF="));
      if (estimatorHealthy) Serial.print(estimate.position, 1);
      else Serial.print(F("off"));
      Serial.print(F(" V="));
      if (estimatorHealthy) Serial.print(estimate.velocity, 0);
      else Serial.print('?');
      Serial.print(F(" AF="));
      if (accelRead && accelSampleCount >= 8) Serial.print(forwardAccel, 0);
      else Serial.print('?');
      Serial.print(F(" AL="));
      if (accelRead && accelSampleCount >= 8) Serial.print(lateralAccel, 0);
      else Serial.print('?');
      Serial.print(F(" YawErr="));
      Serial.print(headingError, 1);
      Serial.print(F(" PWM="));
      Serial.print(basePwm);
      Serial.print(F(" Trim="));
      Serial.println(trim);
    }
    delay(10);
  }

  stopMotors();
  if (movementSucceeded) Serial.println(F("Drive complete: settled within distance tolerance."));
  else Serial.println(failure);
  Serial.print(F("Measured drive (cm): "));
  Serial.println(traveled, 2);
  Serial.print(F("Final drive error (cm): "));
  Serial.println(distanceCm - traveled, 2);
  return movementSucceeded;
}

bool moveForwardCm(float distanceCm) { return moveForwardCm(distanceCm, DEFAULT_DRIVE_PWM); }

bool runTurnPid(float angle, int maxSpeed, bool absoluteTarget) {
  stopMotors();
  movementSucceeded = false;
  if (!isfinite(angle) || maxSpeed <= 0 || !updateImu()) return false;
  const float startYaw = yawDegrees;
  const float targetYaw = absoluteTarget ? angle : startYaw + angle;
  const float degrees = targetYaw - startYaw;
  if (fabs(degrees) <= ANGLE_TOLERANCE_DEG) {
    movementSucceeded = true;
    return true;
  }
  const int pwmCap = constrain(maxSpeed, 1, 255);
  const float goal = fabs(degrees);
  const int direction = degrees > 0 ? 1 : -1;
  const unsigned long startMs = millis();
  unsigned long lastMotionMs = startMs;
  unsigned long lastLogMs = startMs - TURN_LOG_MS;
  unsigned long previousUs = micros();
  unsigned long settledSinceMs = 0;
  bool settling = false;
  bool fineTurning = false;
  int nudgePwm = 0;
  int lastNudgeDirection = 0;
  byte nudgeAttempts = 0;
  unsigned long nudgeStartedMs = 0;
  unsigned long restStartedMs = 0;
  unsigned long nudgeWidthMs = 0;
  unsigned long nudgeLimitMs = TURN_NUDGE_MAX_MS;
  float integralPwm = 0.0f;
  const __FlashStringHelper *failure = F("Turn stopped after 15 seconds.");
  while (millis() - startMs < TURN_TIMEOUT_MS) {
    updateWinchMotor();
    const int key = Serial.read();
    if (key == 'x' || key == 'X') {
      failure = F("Turn canceled.");
      break;
    }
    if (!updateImu()) {
      failure = F("Turn stopped: IMU readings lost.");
      break;
    }
    const unsigned long nowUs = micros();
    const unsigned long nowMs = millis();
    const float dt = (nowUs - previousUs) / 1000000.0f;
    previousUs = nowUs;
    const float relativeYaw = yawDegrees - startYaw;
    const float progress = direction * relativeYaw;
    const float error = targetYaw - yawDegrees;
    const float errorMagnitude = fabs(error);
    if (fabs(filteredYawRate) > TURN_SETTLED_RATE_DPS) lastMotionMs = nowMs;
    int appliedPwm = 0;

    if (progress > goal + TURN_OVERSHOOT_LIMIT_DEG) {
      failure = F("Turn stopped: overshoot limit.");
      break;
    }
    if (progress <= -TURN_WRONG_WAY_DEG) {
      failure = F("Turn stopped: IMU shows rotation away from target.");
      break;
    }
    const bool stalledNearGoal = errorMagnitude <= 7.0f && nowMs - lastMotionMs >= 500;
    if (!fineTurning && (direction * error <= TURN_FINE_ZONE_DEG || stalledNearGoal)) {
      fineTurning = true;
      restStartedMs = nowMs;
      integralPwm = 0.0f;
      stopMotors();
      Serial.println(F("Turn fine approach."));
    }
    if (fineTurning && nudgePwm != 0 &&
        (nowMs - nudgeStartedMs >= nudgeWidthMs || errorMagnitude <= ANGLE_TOLERANCE_DEG)) {
      nudgePwm = 0;
      restStartedMs = nowMs;
      stopMotors();
    }

    if (errorMagnitude <= ANGLE_TOLERANCE_DEG) {
      stopMotors();
      integralPwm = 0.0f;
      if (nowMs - restStartedMs < TURN_NUDGE_REST_MS || fabs(filteredYawRate) > TURN_SETTLED_RATE_DPS) {
        settling = false;
      } else if (!settling) {
        settling = true;
        settledSinceMs = nowMs;
      }
      if (settling && nowMs - settledSinceMs >= TURN_SETTLE_MS) {
        movementSucceeded = true;
        break;
      }
    } else if (fineTurning) {
      settling = false;
      if (nudgePwm == 0 && nowMs - restStartedMs >= TURN_NUDGE_REST_MS &&
          fabs(filteredYawRate) <= TURN_SETTLED_RATE_DPS) {
        const int sign = error > 0.0f ? 1 : -1;
        if (lastNudgeDirection != sign) {
          if (lastNudgeDirection != 0) nudgeLimitMs = max(TURN_NUDGE_MIN_MS, nudgeLimitMs / 2);
          nudgeAttempts = 0;
        }
        lastNudgeDirection = sign;
        if (nudgeAttempts < 3) ++nudgeAttempts;
        nudgePwm = sign * min(pwmCap, min(TURN_NUDGE_MAX_PWM, TURN_NUDGE_PWM + (nudgeAttempts - 1) * 5));
        nudgeWidthMs = (unsigned long)constrain(25.0f + 13.0f * (errorMagnitude - ANGLE_TOLERANCE_DEG),
                                              (float)TURN_NUDGE_MIN_MS, (float)nudgeLimitMs);
        nudgeStartedMs = nowMs;
      }
      appliedPwm = nudgePwm;
      const int motorPwm = TURN_OUTPUT_SIGN * appliedPwm;
      driveMotors(-motorPwm, motorPwm);
    } else {
      settling = false;
      const int approachCap = (int)min((float)pwmCap, TURN_APPROACH_PWM + 4.0f * (errorMagnitude - TURN_FINE_ZONE_DEG));
      const float output = angularPidOutput(error, dt, approachCap, TURN_KP, TURN_KI, TURN_KD, integralPwm);
      const unsigned long boostSteps = (nowMs - lastMotionMs) / TURN_BOOST_INTERVAL_MS;
      if (boostSteps == 0 && output * error <= 0.0f) {
        // Coast while yaw rate is high enough for the derivative term to brake.
        stopMotors();
      } else {
        const int boostFloor = (int)min((unsigned long)approachCap,
                                       MIN_MOTOR_PWM + boostSteps * TURN_PWM_BOOST_STEP);
        const float demandTowardTarget = max(0.0f, error > 0 ? output : -output);
        const int pwm = (int)constrain(demandTowardTarget, (float)boostFloor, (float)approachCap);
        appliedPwm = error > 0 ? pwm : -pwm;
        const int motorPwm = TURN_OUTPUT_SIGN * appliedPwm;
        driveMotors(-motorPwm, motorPwm);
      }
    }
    if (nowMs - lastLogMs >= TURN_LOG_MS && Serial.availableForWrite() >= 58) {
      lastLogMs = nowMs;
      Serial.print(F("Yaw="));
      Serial.print(relativeYaw, 1);
      Serial.print(F(" Err="));
      Serial.print(error, 1);
      Serial.print(F(" Rate="));
      Serial.print(filteredYawRate, 1);
      Serial.print(F(" PWM="));
      Serial.println(appliedPwm);
    }
    delay(10);
  }
  stopMotors();
  if (!movementSucceeded) Serial.println(failure);
  Serial.print(F("Measured turn (degrees): "));
  Serial.println(yawDegrees - startYaw, 1);
  Serial.print(F("Final error (degrees): "));
  Serial.println(targetYaw - yawDegrees, 1);
  return movementSucceeded;
}

// Relative IMU yaw turn. Positive degrees turn left, negative turn right.
bool turnPid(float degrees, int maxSpeed) { return runTurnPid(degrees, maxSpeed, false); }
bool turnPid(float degrees) { return turnPid(degrees, DEFAULT_TURN_PWM); }

void turnLeft(float degrees, int maxSpeed) { turnPid(fabs(degrees), maxSpeed); }
void turnRight(float degrees, int maxSpeed) { turnPid(-fabs(degrees), maxSpeed); }

// The second Uno ignores short low pulses from these serial messages.
void printDemoReading(const __FlashStringHelper *label, long reading, int pwm) {
  Serial.print(label);
  Serial.print(reading);
  Serial.print(F(" | PWM "));
  Serial.println(pwm);
}

void demoRearSonar() {
  Serial.println(F("Rear sonar test (0 cm means no echo)"));
  const unsigned long start = millis();
  unsigned long lastLog = start - DEMO_LOG_MS;
  while (millis() - start < DEMO_SENSOR_MS) {
    const int distance = backSonar.ping_cm();
    const int pwm = map(constrain(distance, 0, DEMO_SONAR_FULL_SPEED_CM),
                        0, DEMO_SONAR_FULL_SPEED_CM, 0, 255);
    driveMotors(0, pwm);
    const unsigned long now = millis();
    if (now - lastLog >= DEMO_LOG_MS) {
      lastLog = now;
      printDemoReading(F("Rear cm: "), distance, pwm);
    }
    delay(SONAR_INTERVAL_MS);
  }
  stopMotors();
}

void demoHeading() {
  Serial.println(F("IMU heading test"));
  const float startYaw = yawDegrees;
  const unsigned long start = millis();
  unsigned long lastLog = start - DEMO_LOG_MS;
  while (millis() - start < DEMO_SENSOR_MS && updateImu()) {
    const float degrees = fabs(yawDegrees - startYaw);
    const float fraction = constrain(degrees / DEMO_HEADING_FULL_SPEED_DEG, 0.0f, 1.0f);
    const int pwm = DEMO_MIN_PWM + fraction * (DEMO_MAX_PWM - DEMO_MIN_PWM);
    driveMotors(pwm, 0);
    const unsigned long now = millis();
    if (now - lastLog >= DEMO_LOG_MS) {
      lastLog = now;
      printDemoReading(F("Yaw change (deg): "), (long)degrees, pwm);
    }
    delay(25);
  }
  stopMotors();
  if (!imuReady) Serial.println(F("IMU heading unavailable"));
}

void demoAcceleration() {
  if (imuAddress == 0) {
    Serial.println(F("IMU acceleration unavailable"));
    return;
  }
  Serial.println(F("IMU acceleration test"));
  const unsigned long start = millis();
  unsigned long lastLog = start - DEMO_LOG_MS;
  while (millis() - start < DEMO_SENSOR_MS) {
    byte data[4];
    if (!imuRead(0x3B, data, sizeof(data))) { // X and Y accelerometer registers.
      stopMotors();
      Serial.println(F("IMU acceleration read failed"));
      return;
    }
    const int16_t rawX = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    const int16_t rawY = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    const long horizontal = max(labs((long)rawX), labs((long)rawY));
    const long magnitude = min(horizontal, DEMO_ACCEL_FULL_SPEED_RAW);
    const int pwm = map(magnitude, 0, DEMO_ACCEL_FULL_SPEED_RAW, DEMO_MIN_PWM, DEMO_MAX_PWM);
    driveMotors(pwm, 0);
    const unsigned long now = millis();
    if (now - lastLog >= DEMO_LOG_MS) {
      lastLog = now;
      printDemoReading(F("Accel horizontal (raw): "), horizontal, pwm);
    }
    delay(25);
  }
  stopMotors();
}

void setup() {
  pinMode(LEFT_MOTORS, OUTPUT);
  pinMode(RIGHT_MOTORS, OUTPUT);
  pinMode(LEFT_MOTOR_DIR, OUTPUT);
  pinMode(RIGHT_MOTOR_DIR, OUTPUT);
  pinMode(MOTOR_OUTPUT, OUTPUT);
  stopMotors();
  beginWinchMotor();
  Serial.println(F("\nMain Uno EKF test (version 6)"));
  Serial.println(USE_FUSED_DISTANCE_CONTROL ? F("Fusion control enabled; sonar safety active.")
                                           : F("Logging filter only; sonar PID controls drive."));
  liftServo.attach(Servo1);
  liftServo.write(0);

  Serial.println(F("Calibrating IMU gyro. Keep the robot still."));
  if (!beginImu()) {
    Serial.println(F("IMU unavailable or calibration failed. No movement."));
    return;
  }
  Serial.println(F("IMU ready. Starting drive and turn in 2 seconds."));
  const unsigned long waitStartedMs = millis();
  while (millis() - waitStartedMs < STARTUP_TURN_WAIT_MS) {
    if (!updateImu()) {
      Serial.println(F("IMU readings lost before start. No movement."));
      return;
    }
    const int key = Serial.read();
    if (key == 'x' || key == 'X') {
      Serial.println(F("Test canceled."));
      return;
    }
    delay(10);
  }
  const float originalHeading = yawDegrees;
  const float finalHeading = originalHeading + STARTUP_TURN_DEGREES;
  Serial.print(F("Starting drive (cm): "));
  Serial.println(STARTUP_DRIVE_CM, 1);
  const bool reachedDistance = moveForwardCm(STARTUP_DRIVE_CM);
  if (!RUN_TURN_AFTER_DRIVE) return;
  if (!reachedDistance && !forwardDriveTimedOut) {
    Serial.println(F("Turn skipped because the drive aborted."));
    return;
  }
  stopMotors();
  const unsigned long pauseStartedMs = millis();
  Serial.println(F("Waiting 5 seconds before the turn."));
  while (millis() - pauseStartedMs < DRIVE_TO_TURN_WAIT_MS) {
    if (!updateImu()) {
      Serial.println(F("Turn skipped: IMU readings lost during the pause."));
      return;
    }
    const int key = Serial.read();
    if (key == 'x' || key == 'X') {
      Serial.println(F("Test canceled."));
      return;
    }
    delay(10);
  }
  Serial.print(F("Turning to heading relative to original (degrees): "));
  Serial.println(STARTUP_TURN_DEGREES, 1);
  if (runTurnPid(finalHeading, DEFAULT_TURN_PWM, true)) Serial.println(F("Turn complete."));
  Serial.print(F("Final heading relative to original (degrees): "));
  Serial.println(yawDegrees - originalHeading, 1);
}

void loop() {
  if (imuReady) updateImu();
  updateWinchMotor();
  delay(10);
}
