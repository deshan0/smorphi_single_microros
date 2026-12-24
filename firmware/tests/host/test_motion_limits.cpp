// Runs on the PC:  g++ -DBOARD_V2_8 -I firmware/smorphi_microros/include firmware/tests/host/test_motion_limits.cpp -o /tmp/m && /tmp/m
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include "motion_limits.h"

static int failures = 0;
static void check(const char *what, bool ok, float value) {
  if (!ok) { printf("FAIL %s: %f\n", what, value); failures++; }
}

static const float DT = CONTROL_PERIOD_MS * 1e-3f;
static const float COUNT = 2.0f * (float)M_PI / COUNTS_PER_REV;  // rad per encoder count

// Simulated motor: stiction, first-order response (~50 ms), quantised encoder, the controller's speed filter.
struct Motor {
  float start_pwm, run_pwm;  // lowest PWM that starts / keeps it turning
  float w = 0, pos = 0, filt = 0, dphi = 0;
  long counts = 0;
  bool blocked = false;
  WheelPI c;
  int pwm = 0;
  Motor(float start, float run) : start_pwm(start), run_pwm(run) {}
  void step(float target) {
    pwm = wheelControl(c, target, filt, dphi, DT);
    for (int i = 0; i < 20; i++) {  // 1 ms physics steps
      float a = std::fabs((float)pwm), wss = 0;
      if (a >= (std::fabs(w) < 0.05f ? start_pwm : run_pwm)) wss = std::copysign((a - MOTOR_PWM_OFFSET) / MOTOR_PWM_PER_RAD, (float)pwm);
      w += (wss - w) * (1 - std::exp(-0.001f / 0.05f));
      if (blocked) w = 0;
      pos += w * 0.001f;
    }
    long now = (long)std::floor(pos / COUNT);
    dphi = (now - counts) * COUNT;
    counts = now;
    filt += SPEED_FILTER_ALPHA * (dphi / DT - filt);
  }
};

// Average speed over 10 s, after 1 s to settle.
static float average(float target, float start, float run) {
  Motor m(start, run);
  for (int i = 0; i < 50; i++) m.step(target);
  float p0 = m.pos;
  for (int i = 0; i < 500; i++) m.step(target);
  return (m.pos - p0) / 10;
}

static void testSlowWheel() {
  for (float speed : {0.05f, 0.1f, 0.2f, 0.4f, 0.6f, 0.69f})
    for (float sign : {1.0f, -1.0f})
      for (float start : {54.0f, 68.0f}) {
        float got = average(sign * speed, start, start == 54 ? 22 : 26);
        printf("  target %+.2f rad/s (start PWM %.0f): average %+.3f\n", sign * speed, start, got);
        check("average slow speed", std::fabs(got - sign * speed) <= 0.1f * speed, got);
      }

  Motor m(68, 26);
  for (int i = 0; i < 100; i++) m.step(0.3f);
  for (int i = 0; i < 100; i++) {
    m.step(0);
    check("zero target gives zero output", m.pwm == 0, m.pwm);
  }

  for (float speed : {0.1f, 0.4f}) {
    Motor b(68, 26);
    for (int i = 0; i < 50; i++) b.step(speed);
    b.blocked = true;
    for (int i = 0; i < 500; i++) b.step(speed);
    b.blocked = false;
    float p0 = b.pos;
    for (int i = 0; i < 50; i++) b.step(speed);  // 1 s after release
    float extra = b.pos - p0 - speed * 1.0f;
    printf("  blocked 10 s at %.1f rad/s, released: %.3f rad extra in the first second\n", speed, extra);
    check("no lunge after release", extra < 0.3f, extra);
  }

  // Direction change: the lag from one direction must not carry over to the other.
  Motor d(68, 26);
  d.blocked = true;
  for (int i = 0; i < 100; i++) d.step(0.3f);
  d.step(-0.3f);
  check("direction change drops the lag", d.c.lag <= 0.3f * DT + 1e-6f && d.pwm == 0, d.c.lag);
}

// The controller before slow driving was added: at and above MIN_WHEEL_RAD_S the output must be the same.
static int oldControl(float &integ, float &last, float target, float measured, float dt) {
  if (target * last <= 0) integ = 0;
  last = target;
  float err = target - measured;
  integ = std::fmax(-WHEEL_I_LIMIT, std::fmin(WHEEL_I_LIMIT, integ + WHEEL_KI * err * dt));
  float u = std::copysign(MOTOR_PWM_PER_RAD * std::fabs(target) + MOTOR_PWM_OFFSET, target) + WHEEL_KP * err + integ;
  float mag = (u * target > 0) ? std::fabs(u) : 0;
  if (mag < MOTOR_PWM_MIN_RUN) mag = MOTOR_PWM_MIN_RUN;
  if (std::fabs(measured) < STALL_RAD_S && mag < MOTOR_PWM_START) mag = MOTOR_PWM_START;
  if (mag > 255) mag = 255;
  return (int)std::lround(std::copysign(mag, target));
}

static void testFastUnchanged() {
  for (float speed : {0.7f, 1.0f, 2.0f, 5.0f, -1.0f, -5.0f}) {
    Motor m(68, 26);
    float integ = 0, last = 0;
    for (int i = 0; i < 200; i++) {
      int want = oldControl(integ, last, speed, m.filt, DT);
      m.step(speed);
      check("unchanged output at normal speed", m.pwm == want, m.pwm - want);
    }
    check("normal speed reached", std::fabs(m.filt - speed) < 0.25f, m.filt);
  }
}

// Steps until the ramp reaches the target; returns the time taken and checks the straight line and the rate.
static float rampTo(Ramp &r, float vx, float vy, float wz, float accel, float track) {
  int n = 0;
  while (n < 1000 && (r.vx != vx || r.vy != vy || r.wz != wz)) {
    Ramp p = r;
    rampStep(r, vx, vy, wz, accel, track, DT);
    check("linear rate", std::hypot(r.vx - p.vx, r.vy - p.vy) <= 2 * accel * DT + 1e-5f, std::hypot(r.vx - p.vx, r.vy - p.vy) / DT);
    check("angular rate", std::fabs(r.wz - p.wz) <= 2 * accel / track * DT + 1e-4f, (r.wz - p.wz) / DT);
    n++;
  }
  return n * DT;
}

static void testRamp() {
  Ramp r;
  float t = rampTo(r, 0.3f, 0, 0, 0.6f, 0.1f);
  check("ramp up time", std::fabs(t - 0.5f) <= 0.021f, t);
  t = rampTo(r, 0, 0, 0, 0.6f, 0.1f);
  check("ramp down time", std::fabs(t - 0.25f) <= 0.021f, t);
  t = rampTo(r, 0, 0, 1.2f, 0.6f, 0.1f);
  check("turn ramp up time", std::fabs(t - 0.2f) <= 0.021f, t);
  t = rampTo(r, 0, 0, 0, 0.6f, 0.1f);
  check("turn ramp down time", std::fabs(t - 0.1f) <= 0.021f, t);
  rampTo(r, 0.3f, 0, 0, 0.6f, 0.1f);
  t = rampTo(r, -0.3f, 0, 0, 0.6f, 0.1f);  // 0.25 s down + 0.5 s up
  check("reversal time", std::fabs(t - 0.75f) <= 0.041f, t);

  // Diagonal start and stop keep the direction of travel.
  Ramp d;
  for (int i = 0; i < 60; i++) {
    bool go = i < 40;
    rampStep(d, go ? 0.2f : 0, go ? -0.1f : 0, 0, 0.6f, 0.1f, DT);
    check("diagonal stays straight", std::fabs(d.vx * -0.1f - d.vy * 0.2f) < 1e-6f, d.vx * -0.1f - d.vy * 0.2f);
  }
  check("diagonal stops at exactly zero", d.vx == 0 && d.vy == 0, d.vx);
}

static void testSpeedLimit() {
  float x = 0.4f, y = -0.3f, z = 5;
  limitSpeed(&x, &y, &z, 0.3f, 3.0f);
  check("speed capped", std::fabs(std::hypot(x, y) - 0.3f) < 1e-5f, std::hypot(x, y));
  check("direction kept", std::fabs(x * -0.3f - y * 0.4f) < 1e-6f, x);
  check("turn capped", z == 3.0f, z);
  x = 0.12f, y = 0, z = -1.2f;
  limitSpeed(&x, &y, &z, 0.3f, 3.0f);
  check("normal command unchanged", x == 0.12f && y == 0 && z == -1.2f, x);
}

int main() {
  testRamp();
  testSpeedLimit();
  testFastUnchanged();
  testSlowWheel();
  printf(failures ? "%d failure(s)\n" : "motion limits OK\n", failures);
  return failures != 0;
}
