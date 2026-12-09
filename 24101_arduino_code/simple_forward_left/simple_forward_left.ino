// Simple motor test: lift the wheels for the first test.
// Reset or power on to run once. Adjust times and speed as needed.
const int LEFT_MOTORS = 5;
const int RIGHT_MOTORS = 6;
const int LEFT_MOTOR_DIR = 8;
const int RIGHT_MOTOR_DIR = 7;
const int MOTOR_OUTPUT = 3;
const int MOTOR_SPEED = 150;
const unsigned long FORWARD_MS = 2000;
const unsigned long LEFT_TURN_MS = 700; // Approximate; calibrate on the robot.

void setup() {
  pinMode(LEFT_MOTORS, OUTPUT);
  pinMode(RIGHT_MOTORS, OUTPUT);
  pinMode(LEFT_MOTOR_DIR, OUTPUT);
  pinMode(RIGHT_MOTOR_DIR, OUTPUT);
  pinMode(MOTOR_OUTPUT, OUTPUT);
  digitalWrite(MOTOR_OUTPUT, LOW);
  analogWrite(LEFT_MOTORS, 0);
  analogWrite(RIGHT_MOTORS, 0);
  delay(3000); // Move hands clear before the motors start.

  // Both sides forward.
  digitalWrite(LEFT_MOTOR_DIR, HIGH);
  digitalWrite(RIGHT_MOTOR_DIR, HIGH);
  analogWrite(LEFT_MOTORS, MOTOR_SPEED);
  analogWrite(RIGHT_MOTORS, MOTOR_SPEED);
  digitalWrite(MOTOR_OUTPUT, HIGH);
  delay(FORWARD_MS);

  // Stop before changing direction, then turn left in place.
  digitalWrite(MOTOR_OUTPUT, LOW);
  analogWrite(LEFT_MOTORS, 0);
  analogWrite(RIGHT_MOTORS, 0);
  digitalWrite(LEFT_MOTOR_DIR, LOW);
  digitalWrite(RIGHT_MOTOR_DIR, HIGH);
  analogWrite(LEFT_MOTORS, MOTOR_SPEED);
  analogWrite(RIGHT_MOTORS, MOTOR_SPEED);
  digitalWrite(MOTOR_OUTPUT, HIGH);
  delay(LEFT_TURN_MS);

  analogWrite(LEFT_MOTORS, 0);
  analogWrite(RIGHT_MOTORS, 0);
  digitalWrite(MOTOR_OUTPUT, LOW);
}

void loop() {}
