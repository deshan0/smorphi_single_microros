// Mecanum kinematics. Wheel order W1 FL, W2 FR, W3 RR, W4 RL.
// Wheel values are sign-corrected: positive = rotation that drives the robot forward.
// Body frame: +x forward, +y left, +wz counter-clockwise.
// trim: the right wheels cover (1 + trim), the left ones (1 - trim) times the nominal distance per turn.
// track: effective half_lx + half_ly (m). Both are per-robot settings.
#pragma once
#include "config.h"

enum { FL = 0, FR = 1, RR = 2, RL = 3 };

// Body velocity (m/s, rad/s) -> wheel angular speeds (rad/s).
static inline void inverseKinematics(float vx, float vy, float wz, float track, float trim, float w[4]) {
  const float rl = WHEEL_RADIUS * (1 - trim), rr = WHEEL_RADIUS * (1 + trim);
  w[FL] = (vx - vy - track * wz) / rl;
  w[FR] = (vx + vy + track * wz) / rr;
  w[RL] = (vx + vy - track * wz) / rl;
  w[RR] = (vx - vy + track * wz) / rr;
}

// Wheel angles or speeds -> body displacement or velocity (same units, per time step).
static inline void forwardKinematics(const float w[4], float track, float trim, float *vx, float *vy, float *wz) {
  const float rl = WHEEL_RADIUS * (1 - trim), rr = WHEEL_RADIUS * (1 + trim);
  const float fl = w[FL] * rl, fr = w[FR] * rr, bl = w[RL] * rl, br = w[RR] * rr;
  *vx = (fl + fr + bl + br) / 4;
  *vy = (-fl + fr + bl - br) / 4;
  *wz = (-fl + fr - bl + br) / (4 * track);
}
