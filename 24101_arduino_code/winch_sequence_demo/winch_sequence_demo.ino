// version 5
// Main Uno claw test on the original D10 servo port.
#include <Servo.h>

const byte WINCH_TX = 1;
const byte MOTOR_ENABLE = 3;
const byte CLAW_SERVO_PIN = 10;

// Timed forward requires a PWM frame first. A legacy receiver ignores it.
const unsigned int WINCH_TIMED_FORWARD_US = 6000;
const unsigned int WINCH_STOP_US = 12000;
const unsigned int WINCH_PWM_FRAME_US = 14000;
const unsigned int WINCH_PWM_DIGIT_BASE_US = 1500;
const unsigned int WINCH_PWM_DIGIT_STEP_US = 120;
const unsigned long WINCH_STOP_MS = WINCH_STOP_US / 1000;
const unsigned long WINCH_REFRESH_MS = 40;

const int CLAW_CLOSED_DEG = 0;
const int CLAW_OPEN_DEG = 90;
const unsigned long CLAW_SETTLE_MS = 1000;

Servo clawServo;

void sendWinchPulse(unsigned int widthUs) {
  // D1 is shared with USB serial output.
  Serial.flush();
  UCSR0B &= ~_BV(TXEN0);
  digitalWrite(WINCH_TX, LOW);
  delayMicroseconds(widthUs);
  digitalWrite(WINCH_TX, HIGH);
  UCSR0B |= _BV(TXEN0);
}

// Runs forward at 0-255 PWM. Zero PWM or duration sends stop only.
// Positive durations shorter than the stop pulse are rounded up to 12 ms.
void runWinch(int pwm, unsigned long durationMs) {
  pwm = constrain(pwm, 0, 255);
  sendWinchPulse(WINCH_STOP_US);
  if (pwm == 0 || durationMs == 0) return;

  // Send the requested PWM as two four-bit values, most significant first.
  delay(1);
  sendWinchPulse(WINCH_PWM_FRAME_US);
  delay(1);
  sendWinchPulse(WINCH_PWM_DIGIT_BASE_US + (pwm >> 4) * WINCH_PWM_DIGIT_STEP_US);
  delay(1);
  sendWinchPulse(WINCH_PWM_DIGIT_BASE_US + (pwm & 0x0F) * WINCH_PWM_DIGIT_STEP_US);
  delay(1);
  sendWinchPulse(WINCH_TIMED_FORWARD_US);

  // Start the clock on the first forward pulse's rising edge.
  const unsigned long startedMs = millis();
  unsigned long lastMovementMs = startedMs;
  const unsigned long stopAfterMs = max(durationMs, WINCH_STOP_MS) - WINCH_STOP_MS;
  delayMicroseconds(150);
  while (true) {
    const unsigned long nowMs = millis();
    const unsigned long elapsedMs = nowMs - startedMs;
    if (elapsedMs >= stopAfterMs) break;
    if (nowMs - lastMovementMs >= WINCH_REFRESH_MS &&
        stopAfterMs - elapsedMs > WINCH_TIMED_FORWARD_US / 1000) {
      sendWinchPulse(WINCH_TIMED_FORWARD_US);
      lastMovementMs = nowMs;
    }
  }
  sendWinchPulse(WINCH_STOP_US);
}

// Command a claw angle and wait before the next command. The servo holds that angle.
void testClaw(int angle, unsigned long holdMs) {
  const int target = constrain(angle, CLAW_CLOSED_DEG, CLAW_OPEN_DEG);
  clawServo.write(target);
  if (!clawServo.attached()) clawServo.attach(CLAW_SERVO_PIN);
  if (!clawServo.attached()) {
    Serial.println(F("Servo library could not attach D10."));
    return;
  }

  Serial.print(F("D10 commanded angle: "));
  Serial.println(target);
  delay(holdMs);
}

void cycleClaw() {
  testClaw(CLAW_OPEN_DEG, CLAW_SETTLE_MS);
  testClaw(CLAW_CLOSED_DEG, CLAW_SETTLE_MS);
}

void setup() {
  digitalWrite(MOTOR_ENABLE, LOW);
  pinMode(MOTOR_ENABLE, OUTPUT);
  digitalWrite(WINCH_TX, HIGH);
  pinMode(WINCH_TX, OUTPUT);

  Serial.begin(9600);
  Serial.println(F("Claw test v5 on D10 (S1). o=open, c=close, t=cycle"));
  cycleClaw();
}

void loop() {
  switch (Serial.read()) {
    case 'o':
    case 'O':
      testClaw(CLAW_OPEN_DEG, 0);
      break;
    case 'c':
    case 'C':
      testClaw(CLAW_CLOSED_DEG, 0);
      break;
    case 't':
    case 'T':
      cycleClaw();
      break;
  }
}
