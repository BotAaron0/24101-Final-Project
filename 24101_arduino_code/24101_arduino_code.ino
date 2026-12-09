// version 30
#include <Servo.h>
#include <NewPing.h>
#include <Wire.h>
#include <math.h>

// Tune these values on the actual robot, starting with low speeds.
const float DISTANCE_KP = 8.0f;          // PWM per cm of remaining distance
const float DISTANCE_KD = 1.0f;          // PWM per cm/s of error change
const float DRIVE_DISTANCE_KI = 2.0f;
const float DRIVE_HEADING_KP = 6.0f;
const float DRIVE_HEADING_KI = 0.5f;
const float DRIVE_HEADING_KD = 0.5f;
const int DRIVE_HEADING_MAX_TRIM = 30;
const float DRIVE_HEADING_ABORT_DEG = 12.0f;
// In the straight-drive bench log, positive trim increased measured yaw.
const int DRIVE_STEERING_SIGN = 1;
const float DRIVE_TOLERANCE_CM = 3.0f;
const unsigned long REAR_REFERENCE_TIMEOUT_MS = 3000;
const unsigned long REAR_REFERENCE_SAMPLE_GAP_MS = 300;
const unsigned long NO_MOTION_TIMEOUT_MS = 2000;
const unsigned long DRIVE_SETTLE_MS = 150;
const int DEFAULT_DRIVE_PWM = 105;
const byte STARTUP_CASE = 2; // Set to 1 for the 47 cm route.
const bool FLIPPED = false;   // false runs the nine-step route; true runs the longer flipped route.
static_assert(STARTUP_CASE == 1 || STARTUP_CASE == 2, "Choose startup case 1 or 2.");
const unsigned int STARTUP_WALL_CM = STARTUP_CASE == 1 ? 47 : 62;
const float NON_FLIPPED_FIRST_WALL_CM = 19.5f * 2.54f;
const unsigned int POST_TURN_BACKUP_CM = STARTUP_WALL_CM - 5;
const int POST_TURN_BACKUP_MAX_PWM = 85;
const unsigned int PICKUP_WALL_CM = 33;
const unsigned int DROP_OFF_WALL_CM = 33;
const unsigned int AFTER_SWING_WALL_CM = 30;
const unsigned int BACK_UP_WALL_CM = 5;
const int MIN_DRIVE_PWM = 65;            // Fixed minimum while driving toward a target.
const int MIN_TURN_PWM = 75;             // Fixed minimum while turning toward a target.
const float DISTANCE_TOLERANCE_CM = 1.0f;
const float ANGLE_TOLERANCE_DEG = 1.5f;
const unsigned long MOVEMENT_TIMEOUT_MS = 15000;
const float DRIVE_MOTION_THRESHOLD_CM = 0.75f;
const float TURN_MOTION_THRESHOLD_DEG = 0.5f;
const unsigned long SONAR_INTERVAL_MS = 60; // Global spacing, including between sensors
const int MAX_INVALID_READINGS = 3;
const unsigned int SONAR_MAX_DISTANCE_CM = 200;
// Gyro tuning: Z must be vertical. Set sign so counterclockwise gives +yaw.
const int GYRO_YAW_SIGN = 1;
const float GYRO_YAW_SCALE = 1.0f;
const float GYRO_DEADBAND_DPS = 0.8f; // Suppresses small residual bias/noise
const float GYRO_FILTER_TAU_S = 0.04f; // Low-pass time constant, seconds
const float TURN_KP = 6.5f;              // PWM per degree of remaining turn
const float TURN_KI = 0.0f;
const float TURN_KD = 1.15f;             // Damping for in-place turns
const float TURN_INTEGRAL_LIMIT = 25.0f; // Maximum integral contribution in PWM
const unsigned long TURN_SETTLE_MS = 150;
const unsigned long TURN_LOG_MS = 200;
const float TURN_SETTLED_RATE_DPS = 3.0f;
const float STARTUP_TURN_DEGREES = 90.0f;
const unsigned long STARTUP_TURN_WAIT_MS = 2000;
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
const int CLAW_OPEN_DEG = 90;
const int CLAW_CLOSED_DEG = 0;
const unsigned long CLAW_SETTLE_MS = 500;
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
// Keep the last heading during a read failure and resume on the next sample.
bool updateImu() {
  if (!imuReady) return false;
  int16_t raw;
  if (!readGyroZ(raw)) {
    lastGyroUs = micros();
    filteredYawRate = 0.0f;
    return false;
  }
  unsigned long now = micros();
  unsigned long elapsed = now - lastGyroUs;
  lastGyroUs = now;
  if (elapsed > GYRO_MAX_SAMPLE_GAP_US) {
    filteredYawRate = 0.0f;
    return false;
  }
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

int pwmTowardTarget(float error, float demand, int minPwm, int maxPwm) {
  if (demand * error <= 0.0f) return 0;
  const int pwm = (int)constrain(fabs(demand), (float)min(minPwm, maxPwm), (float)maxPwm);
  return error > 0.0f ? pwm : -pwm;
}

enum : byte { BOTH_SIDES, LEFT_SIDE_ONLY, RIGHT_SIDE_ONLY };

void applyTurnPwm(int pwm, byte drive) {
  const int motorPwm = TURN_OUTPUT_SIGN * pwm;
  driveMotors(drive == RIGHT_SIDE_ONLY ? 0 : -motorPwm,
              drive == LEFT_SIDE_ONLY ? 0 : motorPwm);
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

struct DriveHeadingHold {
  float targetYaw;
  float integralPwm;
  unsigned long lastUs;
};

int driveHoldingHeading(int basePwm, int pwmCap, DriveHeadingHold &heading);

int driveHoldingHeading(int basePwm, int pwmCap, DriveHeadingHold &heading) {
  const unsigned long nowUs = micros();
  const float dt = (nowUs - heading.lastUs) / 1000000.0f;
  heading.lastUs = nowUs;
  if (basePwm == 0) {
    heading.integralPwm = 0.0f;
    stopMotors();
    return 0;
  }

  const int trimCap = min(DRIVE_HEADING_MAX_TRIM, abs(basePwm) / 2);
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
float lastRearRangeCm = 0.0f; // Zero until the first valid echo.
// True only when the most recent movement reaches its target.
bool movementSucceeded = false;

const __FlashStringHelper *movementTimeout(unsigned long now, unsigned long started,
                                            unsigned long lastMotion) {
  if (now - started >= MOVEMENT_TIMEOUT_MS) return F("Advancing: 15 s motion limit.");
  if (now - lastMotion >= NO_MOTION_TIMEOUT_MS) return F("Advancing: no movement for 2 s.");
  return nullptr;
}

bool pauseIfRequested() {
  const int key = Serial.read();
  if (key != 'x' && key != 'X') return false;
  stopMotors();
  Serial.println(F("Paused. Send r to continue to the next step."));
  while (true) {
    updateImu();
    const int resumeKey = Serial.read();
    if (resumeKey == 'r' || resumeKey == 'R') return true;
    delay(10);
  }
}

bool moveDistance(float target, int maxSpeed, float targetYaw, float toleranceCm, bool dampReversals) {
  stopMotors();
  movementSucceeded = false;
  if (!isfinite(target) || target <= 0 || target > SONAR_MAX_DISTANCE_CM ||
      !isfinite(targetYaw) || maxSpeed <= 0) return false;

  const int pwmCap = constrain(maxSpeed, 1, 255);
  const int searchPwm = min(MIN_DRIVE_PWM, pwmCap);
  DriveHeadingHold heading = {targetYaw, 0.0f, micros()};
  int basePwm = 0;
  const unsigned long startedMs = millis();
  unsigned long lastMotionMs = startedMs;
  unsigned long lastLogMs = startedMs;
  unsigned long previousSampleMs = 0;
  unsigned long settledSinceMs = 0;
  float lastMotionRangeCm = 0.0f;
  float speedCmS = 0.0f;
  float integralPwm = 0.0f;
  bool previousEchoValid = false;
  bool echoMissing = false;
  bool settling = false;
  int lastDriveDirection = 0;
  byte reverseEchoes = 0;

  while (true) {
    updateWinchMotor();
    if (pauseIfRequested()) return false;
    updateImu();
    const unsigned long now = millis();
    const float yawError = targetYaw - yawDegrees;
    if (const __FlashStringHelper *timeout = movementTimeout(now, startedMs, lastMotionMs)) {
      stopMotors();
      Serial.println(timeout);
      break;
    }

    if (!hasPinged || now - lastPingMs >= SONAR_INTERVAL_MS) {
      lastPingMs = now;
      hasPinged = true;
      const unsigned int echoUs = backSonar.ping();
      const bool freshEcho = echoUs != 0;
      const float dt = (now - previousSampleMs) / 1000.0f;
      if (freshEcho) {
        const float newRange = echoUs / (float)US_ROUNDTRIP_CM;
        if (echoMissing) Serial.println(F("Rear wall echo recovered."));
        if (lastMotionRangeCm == 0.0f || fabs(newRange - lastMotionRangeCm) >= DRIVE_MOTION_THRESHOLD_CM) {
          lastMotionRangeCm = newRange;
          lastMotionMs = now;
        }
        if (previousEchoValid && dt > 0.0f) {
          speedCmS += 0.45f * ((newRange - lastRearRangeCm) / dt - speedCmS);
        }
        if ((target - newRange) * (target - lastRearRangeCm) < 0.0f) integralPwm = 0.0f;
        lastRearRangeCm = newRange;
      } else {
        if (!echoMissing) {
          if (lastRearRangeCm > 0.0f) Serial.println(F("No rear echo. Using last range."));
          else Serial.println(F("No rear range yet. Searching forward."));
        }
        speedCmS = 0.0f;
      }
      echoMissing = !freshEcho;
      if (lastRearRangeCm == 0.0f) {
        basePwm = searchPwm;
      } else {
        const float error = target - lastRearRangeCm;
        if (fabs(error) <= toleranceCm) {
          basePwm = 0;
          reverseEchoes = 0;
          integralPwm = 0.0f;
          if (!freshEcho || fabs(speedCmS) > 4.0f) settling = false;
          else if (!settling) {
            settling = true;
            settledSinceMs = now;
          } else if (now - settledSinceMs >= DRIVE_SETTLE_MS) {
            movementSucceeded = true;
            break;
          }
        } else {
          settling = false;
          const float pd = DISTANCE_KP * error - DISTANCE_KD * speedCmS;
          const float demand = pd + integralPwm;
          if (freshEcho && previousEchoValid && (demand < pwmCap || error < 0) &&
              (demand > -pwmCap || error > 0)) {
            integralPwm = constrain(integralPwm + DRIVE_DISTANCE_KI * error * dt, -20.0f, 20.0f);
          }
          const int minPwm = dampReversals && fabs(error) <= 5.0f ? 45 : MIN_DRIVE_PWM;
          basePwm = pwmTowardTarget(error, pd + integralPwm, minPwm, pwmCap);
          if (dampReversals) {
            // Coast across a possible overshoot. Reverse only on three consecutive fresh echoes.
            const int direction = error > 0.0f ? 1 : -1;
            if (lastDriveDirection == -direction) {
              reverseEchoes = freshEcho ? min(3, reverseEchoes + 1) : 0;
              if (reverseEchoes < 3) basePwm = 0;
            } else {
              reverseEchoes = 0;
            }
            if (basePwm != 0) {
              lastDriveDirection = direction;
              reverseEchoes = 0;
            }
          }
        }
      }
      previousEchoValid = freshEcho;
      previousSampleMs = now;
    }
    const int headingLimitedPwm = fabs(yawError) > DRIVE_HEADING_ABORT_DEG
                                     ? constrain(basePwm, -searchPwm, searchPwm) : basePwm;
    const int trim = driveHoldingHeading(headingLimitedPwm, pwmCap, heading);
    if (lastRearRangeCm > 0.0f && headingLimitedPwm != 0 && now - lastLogMs >= TURN_LOG_MS &&
        Serial.availableForWrite() >= 58) {
      lastLogMs = now;
      Serial.print(F("Wall cm="));
      Serial.print(lastRearRangeCm, 1);
      Serial.print(F(" YawErr="));
      Serial.print(yawError, 1);
      Serial.print(F(" PWM="));
      Serial.print(headingLimitedPwm);
      Serial.print(F(" Trim="));
      Serial.println(trim);
    }
    delay(10);
  }
  stopMotors();
  if (lastRearRangeCm > 0.0f) {
    Serial.print(F("Rear wall measured (cm): "));
    Serial.println(lastRearRangeCm, 1);
  }
  Serial.print(F("Drive final yaw error (deg): "));
  Serial.println(targetYaw - yawDegrees, 1);
  return true;
}

// Drive away from a flat rear reference. Measure travel from the first three echoes.
bool moveForwardCm(float distanceCm, int maxSpeed) {
  stopMotors();
  movementSucceeded = false;
  if (!isfinite(distanceCm) || distanceCm < 0 || maxSpeed <= 0 || !imuReady) return false;
  if (distanceCm == 0) {
    movementSucceeded = true;
    return true;
  }

  const int pwmCap = constrain(maxSpeed, 1, 255);
  const float toleranceCm = min(DRIVE_TOLERANCE_CM, distanceCm * 0.10f);
  const unsigned long startedMs = millis();
  unsigned long driveStartedMs = startedMs;
  float samples[3];
  byte sampleCount = 0;
  bool sawReferenceEcho = false;
  int invalidReadings = 0;
  float startDistance = 0.0f;
  DriveHeadingHold heading = {yawDegrees, 0.0f, micros()};
  float traveled = 0.0f;
  float bestTravel = 0.0f;
  float speedCmS = 0.0f;
  float integralPwm = 0.0f;
  int basePwm = 0;
  unsigned long lastSampleMs = startedMs;
  unsigned long lastProgressMs = startedMs;
  unsigned long lastLogMs = startedMs - TURN_LOG_MS;
  unsigned long settledSinceMs = 0;
  bool settling = false;
  const __FlashStringHelper *failure = F("Drive stopped: time limit.");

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
    if (startDistance > 0.0f && now - driveStartedMs >= MOVEMENT_TIMEOUT_MS) break;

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
              if (startDistance + distanceCm + toleranceCm > SONAR_MAX_DISTANCE_CM) {
                failure = F("Drive stopped: target is beyond rear sonar range.");
                break;
              }
              heading = {yawDegrees, 0.0f, micros()};
              driveStartedMs = now;
              lastProgressMs = now;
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
        basePwm = 0;
        driveHoldingHeading(basePwm, pwmCap, heading);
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
      const float newTravel = rangeCm - startDistance;
      if (invalidReadings == 0 && dt > 0.0f) {
        speedCmS += 0.45f * ((newTravel - traveled) / dt - speedCmS);
      } else {
        speedCmS = 0.0f;
      }
      traveled = newTravel;
      lastSampleMs = now;
      invalidReadings = 0;
      if (traveled >= bestTravel + 0.5f) {
        bestTravel = traveled;
        lastProgressMs = now;
      }

      const float error = distanceCm - traveled;
      if (error < -toleranceCm) {
        failure = F("Drive stopped: overshot target or rear echo jumped.");
        break;
      }
      if (error <= toleranceCm) {
        basePwm = 0;
        integralPwm = 0.0f;
        if (fabs(speedCmS) > 4.0f) {
          settling = false;
        } else if (!settling) {
          settling = true;
          settledSinceMs = now;
        } else if (now - settledSinceMs >= DRIVE_SETTLE_MS) {
          movementSucceeded = true;
          break;
        }
      } else {
        settling = false;
        const unsigned long stalledMs = now - lastProgressMs;
        if (stalledMs >= NO_MOTION_TIMEOUT_MS) {
          failure = F("Drive stopped: no forward distance progress.");
          break;
        }
        const float pd = DISTANCE_KP * error - DISTANCE_KD * speedCmS;
        if (pd + integralPwm < pwmCap) {
          integralPwm = min(20.0f, integralPwm + DRIVE_DISTANCE_KI * error * dt);
        }
        basePwm = pwmTowardTarget(error, pd + integralPwm, MIN_DRIVE_PWM, pwmCap);
      }
    }

    const float headingError = heading.targetYaw - yawDegrees;
    if (startDistance > 0.0f && fabs(headingError) > DRIVE_HEADING_ABORT_DEG) {
      failure = F("Drive stopped: heading moved too far from reference.");
      break;
    }
    const int trim = driveHoldingHeading(basePwm, pwmCap, heading);
    if (startDistance > 0.0f && now - lastLogMs >= TURN_LOG_MS && Serial.availableForWrite() >= 58) {
      lastLogMs = now;
      Serial.print(F("Drive cm="));
      Serial.print(traveled, 1);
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
  Serial.println(traveled, 1);
  Serial.print(F("Final drive error (cm): "));
  Serial.println(distanceCm - traveled, 1);
  return movementSucceeded;
}

bool moveForwardCm(float distanceCm) { return moveForwardCm(distanceCm, DEFAULT_DRIVE_PWM); }

// All route headings use the same IMU yaw reference.
bool turnToYaw(float targetYaw, int maxSpeed, byte drive) {
  stopMotors();
  movementSucceeded = false;
  if (!isfinite(targetYaw) || maxSpeed <= 0) return false;
  updateImu();

  const int pwmCap = constrain(maxSpeed, 1, 255);
  const float startYaw = yawDegrees;
  const unsigned long startMs = millis();
  unsigned long lastMotionMs = startMs;
  unsigned long lastLogMs = startMs - TURN_LOG_MS;
  unsigned long previousUs = micros();
  unsigned long settledSinceMs = 0;
  bool settling = false;
  float lastMotionYaw = startYaw;
  float integralPwm = 0.0f;
  while (true) {
    updateWinchMotor();
    if (pauseIfRequested()) return false;
    const bool freshYaw = updateImu();
    const unsigned long nowUs = micros();
    const unsigned long nowMs = millis();
    const float dt = (nowUs - previousUs) / 1000000.0f;
    previousUs = nowUs;
    const float relativeYaw = yawDegrees - startYaw;
    const float error = targetYaw - yawDegrees;
    const float errorMagnitude = fabs(error);
    int appliedPwm = 0;

    if (freshYaw && fabs(yawDegrees - lastMotionYaw) >= TURN_MOTION_THRESHOLD_DEG) {
      lastMotionYaw = yawDegrees;
      lastMotionMs = nowMs;
    }
    if (const __FlashStringHelper *timeout = movementTimeout(nowMs, startMs, lastMotionMs)) {
      stopMotors();
      Serial.println(timeout);
      break;
    }

    if (errorMagnitude <= ANGLE_TOLERANCE_DEG) {
      stopMotors();
      integralPwm = 0.0f;
      if (!freshYaw || fabs(filteredYawRate) > TURN_SETTLED_RATE_DPS) {
        settling = false;
      } else if (!settling) {
        settling = true;
        settledSinceMs = nowMs;
      }
      if (settling && nowMs - settledSinceMs >= TURN_SETTLE_MS) {
        movementSucceeded = true;
        break;
      }
    } else {
      settling = false;
      const float output = angularPidOutput(error, dt, pwmCap, TURN_KP, TURN_KI, TURN_KD,
                                            integralPwm);
      appliedPwm = pwmTowardTarget(error, output, MIN_TURN_PWM, pwmCap);
      applyTurnPwm(appliedPwm, drive);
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
  if (movementSucceeded) Serial.println(F("Turn settled."));
  Serial.print(F("Measured turn (degrees): "));
  Serial.println(yawDegrees - startYaw, 1);
  Serial.print(F("Final error (degrees): "));
  Serial.println(targetYaw - yawDegrees, 1);
  return true;
}

// Relative turn for callers outside the startup route.
bool turnPid(float degrees, int maxSpeed) {
  return turnToYaw(yawDegrees + degrees, maxSpeed, BOTH_SIDES);
}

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

bool reachWallDistance(float targetCm, float targetYaw, bool dampReversals) {
  Serial.print(F("Rear wall target (cm): "));
  Serial.println(targetCm, 2);
  const int maxPwm = dampReversals ? POST_TURN_BACKUP_MAX_PWM : DEFAULT_DRIVE_PWM;
  return moveDistance(targetCm, maxPwm, targetYaw, DISTANCE_TOLERANCE_CM, dampReversals);
}

bool reachWallDistance(float targetCm, float targetYaw) {
  return reachWallDistance(targetCm, targetYaw, false);
}

bool turnRouteHeading(float startingYaw, float offset, byte drive) {
  if (!turnToYaw(startingYaw + offset, DEFAULT_TURN_PWM, drive)) return false;
  Serial.print(F("Yaw change from route start (deg): "));
  Serial.println(yawDegrees - startingYaw, 1);
  return true;
}

bool turnRouteHeading(float startingYaw, float offset) {
  return turnRouteHeading(startingYaw, offset, BOTH_SIDES);
}

bool setClawPosition(int position) {
  stopMotors();
  Serial.print(F("Claw position (deg): "));
  Serial.println(position);
  liftServo.write(position);
  const unsigned long startedMs = millis();
  while (millis() - startedMs < CLAW_SETTLE_MS) {
    if (pauseIfRequested()) return false;
    updateImu();
    delay(10);
  }
  return true;
}

void setup() {
  pinMode(LEFT_MOTORS, OUTPUT);
  pinMode(RIGHT_MOTORS, OUTPUT);
  pinMode(LEFT_MOTOR_DIR, OUTPUT);
  pinMode(RIGHT_MOTOR_DIR, OUTPUT);
  pinMode(MOTOR_OUTPUT, OUTPUT);
  stopMotors();
  beginWinchMotor();
  Serial.println(F("\nMain Uno route (version 30)"));

  Serial.println(F("Calibrating IMU gyro. Keep the robot still."));
  while (!beginImu()) {
    Serial.println(F("IMU calibration failed. Keep still; retrying."));
    delay(500);
  }
  liftServo.attach(Servo1);
  liftServo.write(CLAW_OPEN_DEG);
  Serial.print(F("IMU ready. Starting case "));
  Serial.print(STARTUP_CASE);
  Serial.println(F(" in 2 seconds."));
  const unsigned long waitStartedMs = millis();
  while (millis() - waitStartedMs < STARTUP_TURN_WAIT_MS) {
    updateImu();
    if (pauseIfRequested()) break;
    delay(10);
  }
  const float startingYaw = yawDegrees;
  const float firstTurnOffset = FLIPPED ? -STARTUP_TURN_DEGREES : STARTUP_TURN_DEGREES;
  const float oppositeOffset = 2.0f * firstTurnOffset;
  const float afterPickupOffset = FLIPPED ? 3.0f * firstTurnOffset : firstTurnOffset;
  const float firstTurnYaw = startingYaw + firstTurnOffset;
  const float oppositeYaw = startingYaw + oppositeOffset;
  const float afterPickupYaw = startingYaw + afterPickupOffset;
  turnRouteHeading(startingYaw, firstTurnOffset);
  reachWallDistance(FLIPPED ? STARTUP_WALL_CM : NON_FLIPPED_FIRST_WALL_CM, firstTurnYaw);
  turnRouteHeading(startingYaw, oppositeOffset);
  reachWallDistance(PICKUP_WALL_CM, oppositeYaw);
  setClawPosition(CLAW_CLOSED_DEG);

  reachWallDistance(BACK_UP_WALL_CM, oppositeYaw);
  turnRouteHeading(startingYaw, afterPickupOffset);
  reachWallDistance(FLIPPED ? POST_TURN_BACKUP_CM : BACK_UP_WALL_CM, afterPickupYaw, true);
  turnRouteHeading(startingYaw, oppositeOffset);
  if (FLIPPED) {
    reachWallDistance(DROP_OFF_WALL_CM, oppositeYaw);
    setClawPosition(CLAW_OPEN_DEG);
    reachWallDistance(BACK_UP_WALL_CM, oppositeYaw);
    const float swingOffset = oppositeOffset + firstTurnOffset;
    const float afterSwingOffset = swingOffset - 2.0f * firstTurnOffset;
    turnRouteHeading(startingYaw, swingOffset, LEFT_SIDE_ONLY);
    reachWallDistance(AFTER_SWING_WALL_CM, startingYaw + swingOffset);
    turnRouteHeading(startingYaw, afterSwingOffset);
    reachWallDistance(BACK_UP_WALL_CM, startingYaw + afterSwingOffset);
    turnRouteHeading(startingYaw, 0.0f);
  }
  Serial.println(F("Route complete."));
}

void loop() {
  if (imuReady) updateImu();
  updateWinchMotor();
  delay(10);
}
