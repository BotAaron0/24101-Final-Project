# Two Arduino Unos and a winch motor

This setup uses two Arduino Unos with ELEGOO SmartCar Shield V1.1 boards. Uno 1 sends commands and can control the drive wheels. Uno 2 receives those commands and runs the winch motor through its shield. The first test below needs only the two boards, their supplies, and the winch motor.

## 1. Wire the boards

Switch off both motor supplies and unplug USB while wiring. Use the shield connectors to reach the pins if the shields cover the Uno headers.

| From | To |
| --- | --- |
| Uno 1 shield P8 UART **TXD** (Arduino **D1**) | Uno 2 shield Ultrasonic **ECHO** (Arduino **D12**) |
| Uno 1 shield **GND** | Uno 2 shield **GND** |
| Winch motor’s two leads | Uno 2 shield **M1** |

Each board can keep its own battery. Join the grounds so Uno 2 has the same voltage reference as Uno 1. Keep the battery positives and the shields’ 5 V pins separate. With the power off, check the cable labels at both ends. On Uno 2’s Ultrasonic connector, **TRIG is D13** and **ECHO is D12**. Leave Uno 2’s ECHO pin dedicated to the command wire.

## 2. Upload the sketches

The code blocks are included so this guide can be shared by itself. Paste them into two separate Arduino IDE sketches and select **Arduino Uno** and the corresponding USB port each time. Leave motor power off during uploads. Leave the TXD-to-ECHO jumper disconnected until both uploads finish, since Uno 1 also uses D1 during uploading.

### Uno 2 receiver

This earlier setup uses the receiver code below. Uno 2’s M1 channel uses D6 for speed, D8 for direction, and D3 for driver enable. For the current D13/M2 wiring, see the [current winch receiver sketch](secondarduinocode/secondarduinocode.ino).

```cpp
const byte COMMAND_PIN = 12;
const byte MOTOR_PWM = 6;
const byte MOTOR_DIRECTION = 8;
const byte DRIVER_ENABLE = 3;
const byte OTHER_MOTOR_PWM = 5;
const byte UP_DIRECTION = LOW;
const byte UP_PWM = 90;
const byte DOWN_PWM = 65;
const unsigned long COMMAND_TIMEOUT_MS = 120;

enum Motor { STOPPED, UP, DOWN };
Motor motor = STOPPED;
bool wasLow = false;
unsigned long lowSince = 0;
unsigned long lastCommandAt = 0;

void setMotor(Motor next) {
  if (next == motor) return;
  analogWrite(MOTOR_PWM, 0);
  motor = next;
  if (motor == UP || motor == DOWN) {
    digitalWrite(MOTOR_DIRECTION, motor == UP ? UP_DIRECTION : !UP_DIRECTION);
    analogWrite(MOTOR_PWM, motor == UP ? UP_PWM : DOWN_PWM);
  }
  if (motor == UP) Serial.println(F("M1 UP"));
  else if (motor == DOWN) Serial.println(F("M1 DOWN"));
  else Serial.println(F("M1 STOP"));
}

void setup() {
  pinMode(COMMAND_PIN, INPUT_PULLUP);
  pinMode(DRIVER_ENABLE, OUTPUT);
  digitalWrite(DRIVER_ENABLE, LOW);
  pinMode(MOTOR_PWM, OUTPUT);
  pinMode(MOTOR_DIRECTION, OUTPUT);
  pinMode(OTHER_MOTOR_PWM, OUTPUT);
  analogWrite(MOTOR_PWM, 0);
  analogWrite(OTHER_MOTOR_PWM, 0);
  digitalWrite(DRIVER_ENABLE, HIGH);
  Serial.begin(9600);
  Serial.println(F("Receiver ready on D12. M1 stopped."));
}

void loop() {
  bool low = digitalRead(COMMAND_PIN) == LOW;
  if (low && !wasLow) lowSince = micros();
  if (!low && wasLow) {
    unsigned long pulseWidth = micros() - lowSince;
    lastCommandAt = millis();
    if (pulseWidth >= 3600 && pulseWidth <= 4400) setMotor(UP);
    else if (pulseWidth >= 7600 && pulseWidth <= 8400) setMotor(DOWN);
    else setMotor(STOPPED);
  }
  wasLow = low;
  if (motor != STOPPED && millis() - lastCommandAt >= COMMAND_TIMEOUT_MS) {
    setMotor(STOPPED);
  }
}
```

### Uno 1 test sender

The sender waits for a key before moving anything. Each `u` or `d` jog lasts about 250 ms. `x` stops the jog early. Use one key at a time with **No line ending** in Serial Monitor.

```cpp
const byte COMMAND_PIN = 1;
const byte WHEEL_ENABLE = 3;
const unsigned long JOG_MS = 250;
const unsigned long REFRESH_MS = 40;

void sendPulse(unsigned int widthUs) {
  digitalWrite(COMMAND_PIN, LOW);
  delayMicroseconds(widthUs);
  digitalWrite(COMMAND_PIN, HIGH);
}

void setup() {
  pinMode(WHEEL_ENABLE, OUTPUT);
  digitalWrite(WHEEL_ENABLE, LOW);
  digitalWrite(COMMAND_PIN, HIGH);
  pinMode(COMMAND_PIN, OUTPUT);
  Serial.begin(9600);
  UCSR0B &= ~_BV(TXEN0); // Free D1 for pulses. USB Serial input still works.
  sendPulse(12000);
}

void loop() {
  int key = Serial.read();
  if (key == 'x' || key == 'X') {
    sendPulse(12000);
    return;
  }
  if (key != 'u' && key != 'd') return;

  unsigned int pulseWidth = key == 'u' ? 4000 : 8000;
  unsigned long started = millis();
  unsigned long lastSent = started - REFRESH_MS;
  while (millis() - started < JOG_MS) {
    int nextKey = Serial.read();
    if (nextKey == 'x' || nextKey == 'X') break;
    unsigned long now = millis();
    if (now - lastSent >= REFRESH_MS) {
      sendPulse(pulseWidth);
      lastSent = now;
    }
  }
  sendPulse(12000);
}
```

## 3. Test the winch

1. With power off, reconnect TXD to ECHO. Unload the winch and leave room for it to move in both directions. For the first direction test, you can disconnect the string from the arm and watch the spool.
2. Power both boards and open **Uno 1’s Serial Monitor at 9600 baud**. Send `u` once, then `d` once. The spool should move briefly in opposite directions and stop each time. Uno 1’s monitor can be blank because D1 is sending command pulses. If you have a second monitor connected to **Uno 2**, it shows `M1 UP`, `M1 DOWN`, and `M1 STOP` at **9600 baud**.
3. If `u` unwinds the string when it should wind it, switch `UP_DIRECTION` in the Uno 2 sketch from `LOW` to `HIGH` and re-upload. The `UP_PWM` and `DOWN_PWM` settings control the two speeds on a 0–255 scale.

## Troubleshooting

| What you see | What to check |
| --- | --- |
| Uno 2 is ready, but it never reports `M1 UP` or `M1 DOWN` | Check **GND to GND** first. Then check **Uno 1 TXD/D1 → Uno 2 ECHO/D12**, the selected USB port, and the jumper cables. D12 normally sits HIGH between pulses. |
| Uno 2 reports movement, but the winch stays still | Check Uno 2’s motor battery and switch, the M1 plug, and whether the spool is jammed. |
| The motor stops immediately or runs in short bursts | Uno 2 stops after 120 ms without a command. A sender must repeat the movement pulse while the motor should keep running. The test sender refreshes every 40 ms. |

## Use the link in your own program

Uno 1 holds D1 HIGH at idle and sends a LOW pulse for each command. Use **4 ms for up**, **8 ms for down**, and **12 ms for stop**. Repeat up or down before the receiver’s 120 ms timeout, and send stop when the move finishes. Reserve D1 for that link. Use the receiver on Uno 2 for motor status.

The jog test has no height or end-of-travel sensing. For automatic lift moves, use travel limits. On the original robot, the ultrasonic sensor is on **Uno 1**, with **TRIG on D13** and **ECHO on D12**, and the claw servo signal is on **D10**. Uno 1’s D12 and Uno 2’s D12 are separate pins on separate boards.
