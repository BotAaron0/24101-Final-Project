# CMU 24-101 Final Project

An Arduino warehouse robot with PID control for driving and turning, plus a winch operated by a second Arduino. The project also explores ultrasonic localization in firmware and Jupyter simulations.

| Files | Purpose |
| --- | --- |
| [Main robot firmware](24101_arduino_code/) | Drive-distance and IMU heading control, turns, route sequence, and winch commands. Includes hardware diagnostics. |
| [Forward estimator prototype](24101_arduino_code_ekf_test/) | A 1D Kalman filter estimates position and velocity along the drive axis from IMU acceleration and ultrasonic range. |
| [Planar localization firmware](Ultrasonic_EKF_24_101/Ultrasonic_EKF_24_101/) | Arduino Uno prototype that estimates position and heading from four ultrasonic sensors and motor commands. |
| [Room simulation](Ultrasonic_EKF_Colab.ipynb) | Compares dead reckoning with 2D EKF localization using four idealized ultrasonic beams. |
| [Warehouse simulation](Warehouse_Cone_Ultrasonic_EKF_Colab.ipynb) | Models four finite-angle ultrasonic beams on an approximate course warehouse layout. |

## Arduino

Open the desired sketch folder in Arduino IDE and select your board and serial port. Install Servo and NewPing through Library Manager for the main robot firmware. Open diagnostic sketches individually. Review pin assignments, sensor orientation, and calibration constants before running a route.

The [current winch receiver sketch](24101_arduino_code/secondarduinocode/secondarduinocode.ino) documents the D13/M2 wiring. The [earlier two-Arduino winch guide](24101_arduino_code/uno-winch-setup.md) uses D12/M1 with its own example code. See the [planar localization setup](Ultrasonic_EKF_24_101/Ultrasonic_EKF_24_101/README.md) for sensor wiring and calibration.

## Simulations

Open either notebook in Google Colab or Jupyter with NumPy and Matplotlib, then run the cells in order. The warehouse map and ultrasonic echo model are approximations for comparing estimators.
