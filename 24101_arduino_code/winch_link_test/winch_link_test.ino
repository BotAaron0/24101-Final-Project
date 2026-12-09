// version 6
// Main Uno only. Main D1 -> second D13 and GND -> GND.
// Reset the main Uno to test. The drive wheels stay off.
const byte COMMAND_PIN = 1;
const byte WHEEL_ENABLE = 3;
const unsigned int FORWARD_US = 4000;
const unsigned int BACKWARD_US = 8000;
const unsigned int STOP_US = 12000;
const unsigned long RUN_MS = 2000;
const unsigned long REFRESH_MS = 40;

void sendPulse(unsigned int widthUs) {
  digitalWrite(COMMAND_PIN, LOW);
  delayMicroseconds(widthUs);
  digitalWrite(COMMAND_PIN, HIGH);
}

void runForTest(unsigned int widthUs) {
  const unsigned long started = millis();
  while (millis() - started < RUN_MS) {
    sendPulse(widthUs);
    delay(REFRESH_MS);
  }
  sendPulse(STOP_US);
}

void setup() {
  digitalWrite(WHEEL_ENABLE, LOW);
  pinMode(WHEEL_ENABLE, OUTPUT);
  digitalWrite(COMMAND_PIN, HIGH);
  pinMode(COMMAND_PIN, OUTPUT);
  delay(2000);

  // A visible wire check: these long pulses blink the second Uno's L LED.
  for (byte pulse = 0; pulse < 3; ++pulse) {
    digitalWrite(COMMAND_PIN, LOW);
    delay(350);
    digitalWrite(COMMAND_PIN, HIGH);
    delay(350);
  }

  runForTest(FORWARD_US);
  delay(1000);
  runForTest(BACKWARD_US);
}

void loop() {}
