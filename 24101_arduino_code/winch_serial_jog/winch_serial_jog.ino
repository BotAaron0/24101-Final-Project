// version 2
// Upload to the main Uno only. D1/TXD -> receiver D13/TRIG, GND -> GND.
// Main USB Serial Monitor, 9600 baud: u = forward, d = backward, x = stop.
// With motor power off, p holds D1 LOW for three seconds as a wiring probe.
// D1 sends the winch pulses. Watch the receiver's Serial Monitor for status.
const byte COMMAND_PIN = 1;
const byte WHEEL_ENABLE_PIN = 3;
const unsigned int FORWARD_US = 4000;
const unsigned int BACKWARD_US = 8000;
const unsigned int STOP_US = 12000;
const unsigned long RUN_US = 2000000UL;
const unsigned long REFRESH_US = 40000UL;
const unsigned long PROBE_MS = 3000;

unsigned int movementPulseUs = 0;
unsigned long runStartedUs = 0;
unsigned long lastPulseStartedUs = 0;

void sendPulse(unsigned int widthUs) {
  digitalWrite(COMMAND_PIN, LOW);
  delayMicroseconds(widthUs);
  digitalWrite(COMMAND_PIN, HIGH);
}

void sendMovementPulse() {
  lastPulseStartedUs = micros();
  sendPulse(movementPulseUs);
}

void setup() {
  digitalWrite(WHEEL_ENABLE_PIN, LOW);
  pinMode(WHEEL_ENABLE_PIN, OUTPUT);
  digitalWrite(COMMAND_PIN, HIGH);
  pinMode(COMMAND_PIN, OUTPUT);
  Serial.begin(9600);
  UCSR0B &= ~_BV(TXEN0); // Keep USB serial input and give GPIO control of D1.
  sendPulse(STOP_US);
}

void loop() {
  const int key = Serial.read();
  if (key == 'x' || key == 'X') {
    movementPulseUs = 0;
    sendPulse(STOP_US);
    return;
  }

  if (movementPulseUs == 0) {
    if (key == 'p' || key == 'P') {
      digitalWrite(COMMAND_PIN, LOW);
      delay(PROBE_MS);
      digitalWrite(COMMAND_PIN, HIGH);
      return;
    }
    if (key == 'u' || key == 'U') movementPulseUs = FORWARD_US;
    else if (key == 'd' || key == 'D') movementPulseUs = BACKWARD_US;
    else return;

    sendMovementPulse();
    runStartedUs = micros(); // The receiver starts on the first rising edge.
    return;
  }

  const unsigned long nowUs = micros();
  const unsigned long elapsedUs = nowUs - runStartedUs;
  // End the stop pulse at the two-second mark, when the receiver acts on it.
  const unsigned long stopAtUs = RUN_US - STOP_US;
  if (elapsedUs >= stopAtUs) {
    movementPulseUs = 0;
    sendPulse(STOP_US);
  } else if (nowUs - lastPulseStartedUs >= REFRESH_US &&
             elapsedUs < stopAtUs - movementPulseUs) {
    sendMovementPulse();
  }
}
