// version 1
// Motor test: lift the wheels and disconnect the rear sonar from D13.
// The L LED blinks three times at boot, then lights for A forward and B reverse.
const int CHANNEL_A_PWM = 5;
const int CHANNEL_B_PWM = 6;
const int CHANNEL_A_DIR = 8;
const int CHANNEL_B_DIR = 7;
const int MOTOR_OUTPUT = 3;
const int TEST_PWM = 150;

void testChannel(int pwmPin) {
  digitalWrite(LED_BUILTIN, HIGH);
  analogWrite(pwmPin, TEST_PWM);
  digitalWrite(MOTOR_OUTPUT, HIGH);
  delay(2000);
  digitalWrite(MOTOR_OUTPUT, LOW);
  analogWrite(pwmPin, 0);
  digitalWrite(LED_BUILTIN, LOW);
}

void setup() {
  pinMode(MOTOR_OUTPUT, OUTPUT);
  digitalWrite(MOTOR_OUTPUT, LOW);
  pinMode(CHANNEL_A_PWM, OUTPUT);
  pinMode(CHANNEL_B_PWM, OUTPUT);
  pinMode(CHANNEL_A_DIR, OUTPUT);
  pinMode(CHANNEL_B_DIR, OUTPUT);
  analogWrite(CHANNEL_A_PWM, 0);
  analogWrite(CHANNEL_B_PWM, 0);
  digitalWrite(CHANNEL_A_DIR, HIGH);
  digitalWrite(CHANNEL_B_DIR, LOW);
  pinMode(LED_BUILTIN, OUTPUT);

  for (int blink = 0; blink < 3; blink++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }
  delay(2000);
  testChannel(CHANNEL_A_PWM);
  delay(1000);
  testChannel(CHANNEL_B_PWM);
}

void loop() {}
