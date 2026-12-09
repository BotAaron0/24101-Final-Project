// version 3
// Main UART TX (D1) -> second D13, with GND connected between the boards.
const byte WINCH_COMMAND_PIN = 1;
const unsigned int WINCH_FORWARD_US = 4000;
const unsigned int WINCH_BACKWARD_US = 8000;
const unsigned int WINCH_STOP_US = 12000;
const unsigned long WINCH_REFRESH_MS = 40;
unsigned int winchRunPulseUs = 0;
unsigned long lastWinchPulseMs = 0;

void sendWinchPulse(unsigned int widthUs) {
  // Finish queued diagnostics before using D1 as a GPIO output.
  Serial.flush();
  UCSR0B &= ~_BV(TXEN0);
  digitalWrite(WINCH_COMMAND_PIN, LOW);
  delayMicroseconds(widthUs);
  digitalWrite(WINCH_COMMAND_PIN, HIGH);
  UCSR0B |= _BV(TXEN0);
  lastWinchPulseMs = millis();
}

void winchMotorForward() {
  winchRunPulseUs = WINCH_FORWARD_US;
  sendWinchPulse(winchRunPulseUs);
}

void winchMotorBackward() {
  winchRunPulseUs = WINCH_BACKWARD_US;
  sendWinchPulse(winchRunPulseUs);
}

void winchMotorStop() {
  winchRunPulseUs = 0;
  sendWinchPulse(WINCH_STOP_US);
}

void updateWinchMotor() {
  if (winchRunPulseUs != 0 && millis() - lastWinchPulseMs >= WINCH_REFRESH_MS) {
    sendWinchPulse(winchRunPulseUs);
  }
}

void beginWinchMotor() {
  digitalWrite(WINCH_COMMAND_PIN, HIGH);
  pinMode(WINCH_COMMAND_PIN, OUTPUT);
  Serial.begin(9600);
  winchMotorStop();
}
