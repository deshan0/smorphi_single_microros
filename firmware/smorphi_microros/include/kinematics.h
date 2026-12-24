// Mecanum kinematics. Wheel order W1 FL, W2 FR, W3 RR, W4 RL.
// Wheel values are sign-corrected: positive = rotation that drives the robot forward.
// Body frame: +x forward, +y left, +wz counter-clockwise.
#pragma once
#include "config.h"

enum { FL = 0, FR = 1, RR = 2, RL = 3 };

static const float KIN_L = HALF_LX + HALF_LY;

// Body velocity (m/s, rad/s) -> wheel angular speeds (rad/s).
static inline void inverseKinematics(float vx, float vy, float wz, float w[4]) {
  w[FL] = (vx - vy - KIN_L * wz) / WHEEL_RADIUS;
  w[FR] = (vx + vy + KIN_L * wz) / WHEEL_RADIUS;
  w[RL] = (vx + vy - KIN_L * wz) / WHEEL_RADIUS;
  w[RR] = (vx - vy + KIN_L * wz) / WHEEL_RADIUS;
}

// Wheel angles or speeds -> body displacement or velocity (same units, per time step).
static inline void forwardKinematics(const float w[4], float *vx, float *vy, float *wz) {
  *vx = WHEEL_RADIUS / 4.0f * (w[FL] + w[FR] + w[RL] + w[RR]);
  *vy = WHEEL_RADIUS / 4.0f * (-w[FL] + w[FR] + w[RL] - w[RR]);
  *wz = WHEEL_RADIUS / (4.0f * KIN_L) * (-w[FL] + w[FR] - w[RL] + w[RR]);
}
