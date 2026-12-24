// Runs on the PC:  g++ -DBOARD_V2_8 -I firmware/smorphi_microros/include firmware/tests/host/test_kinematics.cpp -o /tmp/t && /tmp/t
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include "kinematics.h"

static int failures = 0;
static void near(const char *what, float got, float want) {
  if (std::fabs(got - want) > 1e-4f) { printf("FAIL %s: %f, expected %f\n", what, got, want); failures++; }
}

int main() {
  float w[4], x, y, z;
  for (float trim : {0.0f, 0.007f, -0.02f})
    for (float track : {0.100f, 0.097f}) {
      inverseKinematics(0.12f, -0.05f, 0.4f, track, trim, w);
      forwardKinematics(w, track, trim, &x, &y, &z);
      near("round trip vx", x, 0.12f); near("round trip vy", y, -0.05f); near("round trip wz", z, 0.4f);
    }
  inverseKinematics(0.03f, 0, 0, 0.1f, 0, w);
  for (int i = 0; i < 4; i++) near("forward: all wheels +1 rad/s", w[i], 1);
  inverseKinematics(0, 0.03f, 0, 0.1f, 0, w);  // left
  near("left FL", w[FL], -1); near("left FR", w[FR], 1); near("left RR", w[RR], -1); near("left RL", w[RL], 1);
  inverseKinematics(0, 0, 0.3f, 0.1f, 0, w);   // counter-clockwise
  near("ccw FL", w[FL], -1); near("ccw FR", w[FR], 1); near("ccw RR", w[RR], 1); near("ccw RL", w[RL], -1);
  // Robot drifts left because the right wheels cover more ground: positive trim must slow the right side.
  inverseKinematics(0.1f, 0, 0, 0.1f, 0.007f, w);
  if (!(w[FR] < w[FL] && w[RR] < w[RL])) { printf("FAIL trim direction\n"); failures++; }
  printf(failures ? "%d failure(s)\n" : "kinematics OK\n", failures);
  return failures != 0;
}
