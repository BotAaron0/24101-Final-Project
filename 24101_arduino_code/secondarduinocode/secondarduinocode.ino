// version 9
// Main TX goes to D13. Connect the two Arduino grounds.
const byte WINCH_RX = 13;
const byte LOCAL_TEST_PIN = 2; // Held LOW at reset only for a local test.

// M2 is channel A on the SmartCar Shield V1.1.
const byte WINCH_PWM = 5;
const byte WINCH_DIRECTION = 8;
const byte MOTOR_ENABLE = 3;
const byte OTHER_MOTOR_PWM = 6;
const byte DEFAULT_WINCH_PWM = 150;
const unsigned int PWM_DIGIT_BASE_US = 1500;
const unsigned int PWM_DIGIT_STEP_US = 120;
const byte WINCH_FORWARD_LEVEL = HIGH;
const unsigned long COMMAND_TIMEOUT_MS = 120;

enum WinchMotion { STOPPED, FORWARD, BACKWARD };
void setWinchMotion(WinchMotion next, byte pwm);

WinchMotion motion = STOPPED;
bool wasLow = false;
unsigned long lowSinceUs = 0;
unsigned long lastCommandMs = 0;
byte activePwm = 0;
byte requestedPwm = 0;
byte pwmDigitsRemaining = 0;

void stopWinch() {
  digitalWrite(MOTOR_ENABLE, LOW);
  analogWrite(WINCH_PWM, 0);
}

void setWinchMotion(WinchMotion next, byte pwm) {
  if (next == STOPPED) {
    requestedPwm = 0;
    pwmDigitsRemaining = 0;
  }
  if (next == motion && pwm == activePwm) return;
  stopWinch();
  motion = next;
  activePwm = pwm;
  if (next == STOPPED) {
    Serial.println(F("Winch stopped"));
    return;
  }
  digitalWrite(WINCH_DIRECTION, next == FORWARD ? WINCH_FORWARD_LEVEL : !WINCH_FORWARD_LEVEL);
  analogWrite(WINCH_PWM, activePwm);
  digitalWrite(MOTOR_ENABLE, HIGH);
  Serial.println(next == FORWARD ? F("Winch forward") : F("Winch backward"));
}

void setup() {
  pinMode(WINCH_RX, INPUT_PULLUP);
  pinMode(LOCAL_TEST_PIN, INPUT_PULLUP);
  pinMode(MOTOR_ENABLE, OUTPUT);
  pinMode(WINCH_PWM, OUTPUT);
  pinMode(WINCH_DIRECTION, OUTPUT);
  pinMode(OTHER_MOTOR_PWM, OUTPUT);
  analogWrite(OTHER_MOTOR_PWM, 0);
  stopWinch();
  Serial.begin(9600);
  if (digitalRead(LOCAL_TEST_PIN) == LOW) {
    // Confirm the receiver's own motor pins with the UART jumper unplugged.
    delay(500);
    if (digitalRead(LOCAL_TEST_PIN) == LOW) {
      setWinchMotion(FORWARD, DEFAULT_WINCH_PWM);
      delay(500);
      setWinchMotion(STOPPED, 0);
      delay(500);
      setWinchMotion(BACKWARD, DEFAULT_WINCH_PWM);
      delay(500);
      setWinchMotion(STOPPED, 0);
    }
  }
  Serial.println(F("Winch receiver version 9 ready on D13, motor M2"));
}

void handleWinchPulse(unsigned long width, unsigned long nowMs) {
  const unsigned int halfStep = PWM_DIGIT_STEP_US / 2;
  if (width >= 11600 && width <= 12400) {
    setWinchMotion(STOPPED, 0);
  } else if (width >= 13600 && width <= 14400 && motion == STOPPED) {
    requestedPwm = 0;
    pwmDigitsRemaining = 2;
    lastCommandMs = nowMs;
  } else if (pwmDigitsRemaining != 0) {
    if (width >= PWM_DIGIT_BASE_US - halfStep &&
        width < PWM_DIGIT_BASE_US + 15 * PWM_DIGIT_STEP_US + halfStep) {
      const byte digit = (width + halfStep - PWM_DIGIT_BASE_US) / PWM_DIGIT_STEP_US;
      requestedPwm = (requestedPwm << 4) | digit;
      --pwmDigitsRemaining;
    } else {
      setWinchMotion(STOPPED, 0);
    }
  } else if (width >= 5600 && width <= 6400 && requestedPwm != 0) {
    lastCommandMs = nowMs;
    setWinchMotion(FORWARD, requestedPwm);
  } else if (width >= 3600 && width <= 4400) {
    requestedPwm = 0;
    lastCommandMs = nowMs;
    setWinchMotion(FORWARD, DEFAULT_WINCH_PWM);
  } else if (width >= 7600 && width <= 8400) {
    requestedPwm = 0;
    lastCommandMs = nowMs;
    setWinchMotion(BACKWARD, DEFAULT_WINCH_PWM);
  }
}

void loop() {
  const unsigned long nowMs = millis();
  if (nowMs - lastCommandMs >= COMMAND_TIMEOUT_MS &&
      (motion != STOPPED || requestedPwm != 0 || pwmDigitsRemaining != 0)) {
    setWinchMotion(STOPPED, 0);
  }
  const bool low = digitalRead(WINCH_RX) == LOW;
  if (low && !wasLow) lowSinceUs = micros();
  if (!low && wasLow) handleWinchPulse(micros() - lowSinceUs, nowMs);
  wasLow = low;
}
