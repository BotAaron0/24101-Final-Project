// version 2
// Upload to the second Uno. Main D1/TXD -> second D13/TRIG, GND -> GND.
// Leave the winch on M2. Read this Uno's Serial Monitor at 9600 baud.
const byte COMMAND_PIN = 13;
const byte WINCH_PWM = 5;
const byte WINCH_DIRECTION = 7;
const byte DRIVER_ENABLE = 3;
const byte OTHER_MOTOR_PWM = 6;
const byte WINCH_SPEED = 150;
const byte WINCH_FORWARD_LEVEL = HIGH;
const unsigned long COMMAND_TIMEOUT_MS = 120;
const unsigned long REPORT_INTERVAL_MS = 1000;

enum WinchMotion { STOPPED, FORWARD, BACKWARD };
void setWinchMotion(WinchMotion next);

WinchMotion motion = STOPPED;
bool wasLow = false;
unsigned long lowSinceUs = 0;
unsigned long lastMovementMs = 0;
unsigned long lastReportMs = 0;
unsigned long shortestLowUs = 0;
unsigned long longestLowUs = 0;
unsigned int edges = 0;
unsigned int pulses = 0;
unsigned int movementCommands = 0;
unsigned int stopCommands = 0;

void setWinchMotion(WinchMotion next) {
  if (next == motion) return;
  digitalWrite(DRIVER_ENABLE, LOW);
  analogWrite(WINCH_PWM, 0);
  motion = next;
  if (next == STOPPED) return;

  digitalWrite(WINCH_DIRECTION, next == FORWARD ? WINCH_FORWARD_LEVEL : !WINCH_FORWARD_LEVEL);
  analogWrite(WINCH_PWM, WINCH_SPEED);
  digitalWrite(DRIVER_ENABLE, HIGH);
}

void handlePulse(unsigned long widthUs, unsigned long nowMs) {
  if (pulses == 0 || widthUs < shortestLowUs) shortestLowUs = widthUs;
  if (widthUs > longestLowUs) longestLowUs = widthUs;
  ++pulses;

  if (widthUs >= 3600 && widthUs <= 4400) {
    ++movementCommands;
    lastMovementMs = nowMs;
    setWinchMotion(FORWARD);
  } else if (widthUs >= 7600 && widthUs <= 8400) {
    ++movementCommands;
    lastMovementMs = nowMs;
    setWinchMotion(BACKWARD);
  } else if (widthUs >= 11600 && widthUs <= 12400) {
    ++stopCommands;
    setWinchMotion(STOPPED);
  }
}

void reportLink(bool low) {
  Serial.print(F("D13="));
  Serial.print(low ? 0 : 1);
  Serial.print(F(" edges="));
  Serial.print(edges);
  Serial.print(F(" us="));
  Serial.print(shortestLowUs);
  Serial.print('-');
  Serial.print(longestLowUs);
  Serial.print(F(" move="));
  Serial.print(movementCommands);
  Serial.print(F(" s="));
  Serial.println(stopCommands);
  edges = 0;
  pulses = 0;
  movementCommands = 0;
  stopCommands = 0;
  shortestLowUs = 0;
  longestLowUs = 0;
}

void setup() {
  digitalWrite(DRIVER_ENABLE, LOW);
  pinMode(DRIVER_ENABLE, OUTPUT);
  pinMode(WINCH_PWM, OUTPUT);
  pinMode(WINCH_DIRECTION, OUTPUT);
  pinMode(OTHER_MOTOR_PWM, OUTPUT);
  analogWrite(WINCH_PWM, 0);
  analogWrite(OTHER_MOTOR_PWM, 0);
  pinMode(COMMAND_PIN, INPUT_PULLUP);
  Serial.begin(9600);
  Serial.println(F("D13 winch diagnostic ready"));
}

void loop() {
  const bool low = digitalRead(COMMAND_PIN) == LOW;
  const unsigned long nowMs = millis();
  if (low != wasLow) {
    const unsigned long edgeUs = micros();
    ++edges;
    if (low) lowSinceUs = edgeUs;
    else handlePulse(edgeUs - lowSinceUs, nowMs);
    wasLow = low;
  }

  if (motion != STOPPED && nowMs - lastMovementMs >= COMMAND_TIMEOUT_MS) {
    setWinchMotion(STOPPED);
  }

  // A full report fits in the Uno's TX buffer, so printing won't wait for UART.
  if (nowMs - lastReportMs >= REPORT_INTERVAL_MS && Serial.availableForWrite() >= 63) {
    lastReportMs = nowMs;
    reportLink(low);
  }
}
