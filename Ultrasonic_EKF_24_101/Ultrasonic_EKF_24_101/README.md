# 24-101 four-ultrasonic EKF — integration starter

Arduino Uno R3 sketch (`Ultrasonic_EKF_24_101.ino`) for estimating planar pose `(x,y,heading)` without wheel encoders or an IMU.

## Before connecting motors

1. Measure the real rig and replace `ROOM_W`, `ROOM_H`. The placeholder room is **not** the course warehouse geometry.
2. Define coordinate axes and actual starting pose `START_X`, `START_Y`, `START_THETA_DEG`.
3. Wire the four sensors and edit `trigPins[]`, `echoPins[]` to avoid all your motor shield's occupied pins. **The sample pins are not guaranteed to be free.**
4. Measure the sensor position and orientation relative to the robot center (`sensorX/Y/Angle`). Rigidly mount sensors.
5. Calibrate both motors: command signed PWM values, measure travel distance/time, estimate `LEFT_MPS_AT_255` and `RIGHT_MPS_AT_255`; measure wheel-center spacing `TRACK_WIDTH_M`. Actual motor PWM response is nonlinear, so improve this with a lookup table if needed.
6. Fit the sensor noise standard deviation from multiple stationary samples. Edit `SIGMA_RANGE_M`. Outlier rejection is included, but misses and multipath may still break localization.
7. Do not trust wall-only ray casting when a beam could see shelves, packages, conveyors, or internal framing. Add map geometry to `rangeModel()` or skip affected sensors. Otherwise EKF corrections can be worse than dead reckoning.
8. Add your existing motor controller inside `loop()`. Whenever it commands motors, ALSO call `setMotorCommands(signedLeftPWM, signedRightPWM)` with the actual values. This starter does not energize or control motors by itself.

## Recommended bring-up

- Start with robot stationary and wheel commands zero. Log `ms,x_m,y_m,heading_deg,sigma_x_m,sigma_y_m,accepted,rejected,timeouts` using Arduino Serial Monitor at 115200 baud.
- Verify individually: hold robot at surveyed poses, compare measured ranges against model predictions. If most readings reject, don't drive.
- Drive a straight, measured path with no nearby shelves, tune PWM-to-speed gains, heading sign, `SIGMA_RANGE_M`, and motion uncertainty.
- Compare against tape-measured ground truth over repeated runs; never assume low covariance means accurate localization.
- Keep a reliable timed-motion controller as a fallback for graded demonstrations.

## Mathematical model

`x' = x + v cos(theta + omega dt / 2) dt`; `y' = y + v sin(theta + omega dt / 2) dt`; `theta' = theta + omega dt`.
`v=(v_R+v_L)/2`, `omega=(v_R-v_L)/track_width` derived from calibrated commanded PWM, NOT encoders.

Each ultrasonic update uses expected distance from a ray to the rectangular boundary, a numerical measurement Jacobian, 3-sigma innovation gating, and Joseph covariance update. Sensors fire sequentially.

## Limitations

- This is a starting integration sketch, **not a tested deployable solution on your robot**. Compilation and hardware verification are still required.
- Arduino Uno SRAM is limited; matrices are fixed 3x3, no dynamic allocation.
- Readings are assumed point rays. HC-SR04-type sensors have wide beams, reflected echoes, minimum range limits, and crosstalk.
- A basic EKF cannot solve multimodal ambiguity or global localization. It needs a credible initial pose.
- Blocking `pulseIn` and inter-sensor delays slow the loop; consider an independent navigation controller, or nonblocking capture, if timing is critical.
- Calibration motor command-to-speed is approximate; starts/stops and carrying loads change the dynamics.
- Keep course requirements on permitted GenAI assistance and report attribution in mind.
