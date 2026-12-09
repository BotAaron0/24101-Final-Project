// version 1
#include <NewPing.h>

// Elegoo ultrasonic connector: TRIG D13, ECHO D12, 5V and GND.
const int TRIGGER_PIN = 13;
const int ECHO_PIN = 12;
const int MOTOR_ENABLE_PIN = 3;
const unsigned int MAX_DISTANCE_CM = 200;
const unsigned long SAMPLE_INTERVAL_MS = 100;

NewPing sonar(TRIGGER_PIN, ECHO_PIN, MAX_DISTANCE_CM);

void setup() {
  digitalWrite(MOTOR_ENABLE_PIN, LOW);
  pinMode(MOTOR_ENABLE_PIN, OUTPUT); // Keep the drive motors stopped during the test.
  Serial.begin(9600);
  Serial.print(F("Ultrasonic test: trigger "));
  Serial.print(TRIGGER_PIN);
  Serial.print(F(", echo "));
  Serial.println(ECHO_PIN);
  Serial.println(F("Place a flat object 20-100 cm in front of the sensor."));
}

void loop() {
  unsigned int distance = sonar.ping_cm();
  if (distance == 0) {
    Serial.println(F("No valid echo"));
  } else {
    Serial.print(F("Distance: "));
    Serial.print(distance);
    Serial.println(F(" cm"));
  }
  delay(SAMPLE_INTERVAL_MS);
}
