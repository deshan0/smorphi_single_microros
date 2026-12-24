// Motion limits and the wheel speed controller. No Arduino code, so it also runs in the PC tests.
#pragma once
#include <math.h>

#include "config.h"

// ---------------- Body command limits ----------------
// Caps the length of (vx, vy), keeping its direction, and |wz|.
static inline void limitSpeed(float *vx, float *vy, float *wz, float max_v, float max_w) {
  float v = hypotf(*vx, *vy);
  if (v > max_v) {
    *vx *= max_v / v;
    *vy *= max_v / v;
  }
  *wz = fmaxf(-max_w, fminf(max_w, *wz));
}

// Acceleration limit. (vx, vy) moves as one vector, so starting and stopping don't bend the direction of travel.
struct Ramp {
  float vx = 0, vy = 0, wz = 0;
};

// Moves the ramp one step towards the target. Slowing down (or reversing) may use twice the acceleration.
static inline void rampStep(Ramp &r, float vx, float vy, float wz, float accel, float track, float dt) {
  float dx = vx - r.vx, dy = vy - r.vy, d = hypotf(dx, dy);
  bool slowing = hypotf(vx, vy) < hypotf(r.vx, r.vy) - 1e-6f || vx * r.vx + vy * r.vy < 0;
  float step = accel * (slowing ? 2 : 1) * dt;
  if (d > step) {
    r.vx += dx * step / d;
    r.vy += dy * step / d;
  } else {
    r.vx = vx;
    r.vy = vy;
  }
  float dw = wz - r.wz;
  slowing = fabsf(wz) < fabsf(r.wz) - 1e-6f || wz * r.wz < 0;
  step = accel / track * (slowing ? 2 : 1) * dt;  // wheels see about the same acceleration
  r.wz = fabsf(dw) > step ? r.wz + copysignf(step, dw) : wz;
}

// ---------------- Wheel speed controller ----------------
// Feed-forward from the calibrated motor model (config.h) + PI on the error, with start kick and minimum running PWM.
// Below MIN_WHEEL_RAD_S the motors can't turn steadily: the wheel then moves in short bursts at that speed
// whenever it lags behind the wanted angle, so the average speed is right.
struct WheelPI {
  float integ = 0;
  float last_target = 0;
  float lag = 0;        // slow driving: wanted minus measured wheel angle, in the target direction (rad)
  bool burst = false;   // slow driving: motor on
};

// target, measured: rad/s. dphi: measured wheel angle change in this step (rad). Returns PWM -255..255.
static inline int wheelControl(WheelPI &c, float target, float measured, float dphi, float dt) {
  if (fabsf(target) < 1e-3f) {
    c = WheelPI();
    return 0;
  }
  if (target * c.last_target <= 0) c = WheelPI();  // start or direction change: drop old integral and lag
  c.last_target = target;

  if (fabsf(target) < MIN_WHEEL_RAD_S) {
    // The lag is bounded, so a blocked wheel never "catches up" with a lunge when released.
    c.lag += fabsf(target) * dt - copysignf(1.0f, target) * dphi;
    c.lag = fmaxf(-SLOW_LAG_MIN, fminf(SLOW_LAG_MAX, c.lag));
    if (c.lag >= SLOW_LAG_START) c.burst = true;
    if (c.lag <= 0) c.burst = false;
    if (!c.burst) {
      c.integ = 0;
      return 0;
    }
    target = copysignf(MIN_WHEEL_RAD_S, target);
  } else {
    c.lag = 0;
    c.burst = false;
  }

  float err = target - measured;
  c.integ = fmaxf(-WHEEL_I_LIMIT, fminf(WHEEL_I_LIMIT, c.integ + WHEEL_KI * err * dt));
  float u = copysignf(MOTOR_PWM_PER_RAD * fabsf(target) + MOTOR_PWM_OFFSET, target) + WHEEL_KP * err + c.integ;

  // Never drive against the target direction; keep at least the minimum running PWM.
  float mag = (u * target > 0) ? fabsf(u) : 0;
  if (mag < MOTOR_PWM_MIN_RUN) mag = MOTOR_PWM_MIN_RUN;
  // Static friction: a stopped wheel needs a kick to start.
  if (fabsf(measured) < STALL_RAD_S && mag < MOTOR_PWM_START) mag = MOTOR_PWM_START;
  if (mag > 255) mag = 255;
  return (int)lroundf(copysignf(mag, target));
}
