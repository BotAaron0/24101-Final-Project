// version 1
#ifndef FORWARD_ESTIMATE_H
#define FORWARD_ESTIMATE_H

#include <math.h>

// Position and velocity along the drive axis, in cm and cm/s.
struct ForwardEstimate {
  float position = 0.0f;
  float velocity = 0.0f;
  float p00 = 0.25f;
  float p01 = 0.0f;
  float p11 = 100.0f;

  void predict(float acceleration, float dt) {
    const float dt2 = dt * dt;
    const float accelVariance = 6400.0f;
    position += velocity * dt + 0.5f * acceleration * dt2;
    velocity += acceleration * dt;
    p00 += 2.0f * dt * p01 + dt2 * p11 + 0.25f * accelVariance * dt2 * dt2;
    p01 += dt * p11 + 0.5f * accelVariance * dt2 * dt;
    p11 += accelVariance * dt2;
  }

  bool observe(float sonarPosition) {
    const float sonarVariance = 0.64f; // 0.8 cm nominal measurement noise.
    const float innovation = sonarPosition - position;
    const float variance = p00 + sonarVariance;
    if (fabsf(innovation) > fmaxf(6.0f, 3.0f * sqrtf(variance))) return false;

    const float kPosition = p00 / variance;
    const float kVelocity = p01 / variance;
    position += kPosition * innovation;
    velocity += kVelocity * innovation;
    p11 -= kVelocity * p01;
    p01 *= 1.0f - kPosition;
    p00 *= 1.0f - kPosition;
    return true;
  }
};

#endif
