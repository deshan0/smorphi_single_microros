#include "base_controller.h"

#include <Arduino.h>
#include <esp_task_wdt.h>
#include <math.h>

#include "config.h"
#include "encoders.h"
#include "kinematics.h"
#include "motors.h"
#include "settings.h"

static portMUX_TYPE state_mux = portMUX_INITIALIZER_UNLOCKED;
static BaseState state;
static float cmd_vx, cmd_vy, cmd_wz;
static uint32_t cmd_time_ms;
static bool enabled = false;
static bool stop_robot = false, stop_all = false;
static bool updating = false, parked = false;  // firmware update; parked = zero output written

void baseSetCommand(float vx, float vy, float wz) {
  if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) return;  // NaN/inf: ignore, the timeout stops the robot
  portENTER_CRITICAL(&state_mux);
  cmd_vx = vx;
  cmd_vy = vy;
  cmd_wz = wz;
  cmd_time_ms = millis();
  portEXIT_CRITICAL(&state_mux);
}

void baseSetEnabled(bool en) {
  portENTER_CRITICAL(&state_mux);
  enabled = en;
  cmd_vx = cmd_vy = cmd_wz = 0;
  portEXIT_CRITICAL(&state_mux);
}

static void setStop(bool *flag, bool on) {
  portENTER_CRITICAL(&state_mux);
  *flag = on;
  cmd_vx = cmd_vy = cmd_wz = 0;  // never resume an old command when the stop is released
  portEXIT_CRITICAL(&state_mux);
}
void baseSetStop(bool on) { setStop(&stop_robot, on); }
void baseSetStopAll(bool on) { setStop(&stop_all, on); }

void baseGetState(BaseState *out) {
  portENTER_CRITICAL(&state_mux);
  *out = state;
  portEXIT_CRITICAL(&state_mux);
}

const char *baseStopState() {
  portENTER_CRITICAL(&state_mux);
  bool one = stop_robot, all = stop_all;
  portEXIT_CRITICAL(&state_mux);
  return all ? "all" : one ? "robot" : "no";
}

// ---------------- Firmware update ----------------
static void setUpdating(bool on) {
  portENTER_CRITICAL(&state_mux);
  updating = on;
  parked = false;
  cmd_vx = cmd_vy = cmd_wz = 0;
  portEXIT_CRITICAL(&state_mux);
}

bool baseStartUpdate() {
  baseSetEnabled(false);
  setUpdating(true);
  for (int ms = 0; ms < 500; ms++) {
    delay(1);
    portENTER_CRITICAL(&state_mux);
    bool done = parked;
    portEXIT_CRITICAL(&state_mux);
    if (done) {
      // A flash erase stops the control task for longer than usual: it must not reset the chip in mid-update.
      esp_task_wdt_init(UPDATE_WATCHDOG_S, true);
      return true;
    }
  }
  return false;
}

void baseEndUpdate() {
  esp_task_wdt_init(CONTROL_WATCHDOG_S, true);
  setUpdating(false);
}

// ---------------- Wheel speed controller ----------------
// Feed-forward from the calibrated motor model (config.h) + PI on the error, with start kick and minimum running PWM.
struct WheelPI {
  float integ = 0;
  float last_target = 0;
};
static WheelPI pi[4];

static int wheelControl(int w, float target, float measured, float dt) {
  WheelPI &c = pi[w];
  if (fabsf(target) < 1e-3f) {
    c.integ = 0;
    c.last_target = 0;
    return 0;
  }
  if (fabsf(target) < MIN_WHEEL_RAD_S) target = copysignf(MIN_WHEEL_RAD_S, target);
  if (target * c.last_target <= 0) c.integ = 0;  // direction change: drop old integral
  c.last_target = target;

  float err = target - measured;
  c.integ = constrain(c.integ + WHEEL_KI * err * dt, -WHEEL_I_LIMIT, WHEEL_I_LIMIT);
  float u = copysignf(MOTOR_PWM_PER_RAD * fabsf(target) + MOTOR_PWM_OFFSET, target) + WHEEL_KP * err + c.integ;

  // Never drive against the target direction; keep at least the minimum running PWM.
  float mag = (u * target > 0) ? fabsf(u) : 0;
  if (mag < MOTOR_PWM_MIN_RUN) mag = MOTOR_PWM_MIN_RUN;
  // Static friction: a stopped wheel needs a kick to start.
  if (fabsf(measured) < STALL_RAD_S && mag < MOTOR_PWM_START) mag = MOTOR_PWM_START;
  if (mag > 255) mag = 255;
  return (int)lroundf(copysignf(mag, target));
}

// ---------------- Control task ----------------
static void controlTask(void *) {
  esp_task_wdt_add(NULL);
  int32_t prev[4];
  encodersRead(prev);
  float filt[4] = {0, 0, 0, 0};
  float x = 0, y = 0, th = 0;
  int64_t last_us = esp_timer_get_time();
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    esp_task_wdt_reset();
    int64_t now_us = esp_timer_get_time();
    float dt = (now_us - last_us) * 1e-6f;
    last_us = now_us;
    if (dt <= 0) continue;

    // 1. Encoders -> wheel angle change and filtered speed.
    int32_t now[4];
    encodersRead(now);
    float dphi[4];
    for (int w = 0; w < 4; w++) {
      dphi[w] = (now[w] - prev[w]) * (2.0f * (float)M_PI / robot.counts);
      prev[w] = now[w];
      filt[w] += SPEED_FILTER_ALPHA * (dphi[w] / dt - filt[w]);
    }

    // 2. Odometry from counted ticks (midpoint heading).
    float dx, dy, dth;
    forwardKinematics(dphi, robot.track, robot.trim, &dx, &dy, &dth);
    float mid = th + 0.5f * dth;
    x += dx * cosf(mid) - dy * sinf(mid);
    y += dx * sinf(mid) + dy * cosf(mid);
    th = atan2f(sinf(th + dth), cosf(th + dth));
    float mvx, mvy, mwz;
    forwardKinematics(filt, robot.track, robot.trim, &mvx, &mvy, &mwz);

    // 3. Command with safety timeout.
    float vx, vy, wz;
    bool active, parking;
    portENTER_CRITICAL(&state_mux);
    parking = updating && !parked;
    active = enabled && !updating && !stop_robot && !stop_all && (millis() - cmd_time_ms) < CMD_TIMEOUT_MS;
    vx = cmd_vx;
    vy = cmd_vy;
    wz = cmd_wz;
    portEXIT_CRITICAL(&state_mux);
    if (!active) vx = vy = wz = 0;

    // 4. Wheel targets, scaled down together if any wheel would exceed the limit.
    float target[4];
    inverseKinematics(vx, vy, wz, robot.track, robot.trim, target);
    float peak = 0;
    for (int w = 0; w < 4; w++) peak = fmaxf(peak, fabsf(target[w]));
    if (peak > MAX_WHEEL_RAD_S)
      for (int w = 0; w < 4; w++) target[w] *= MAX_WHEEL_RAD_S / peak;

    // 5. Wheel PI -> motors.
    int pwm[4];
    for (int w = 0; w < 4; w++) pwm[w] = wheelControl(w, target[w], filt[w], dt);
    if (parking) motorsRewrite();  // really send the zeros, even if they were sent before
    bool motors_ok = motorsWrite(pwm);

    // 6. Share state.
    portENTER_CRITICAL(&state_mux);
    state.x = x;
    state.y = y;
    state.theta = th;
    state.vx = mvx;
    state.vy = mvy;
    state.wz = mwz;
    if (!motors_ok) state.motor_errors++;
    if (parking && motors_ok && updating) parked = true;
    for (int w = 0; w < 4; w++) {
      state.target[w] = target[w];
      state.measured[w] = filt[w];
      state.pwm[w] = pwm[w];
    }
    portEXIT_CRITICAL(&state_mux);
  }
}

bool baseBegin() {
  if (!motorsBegin()) return false;
  encodersBegin();
  // If the control task ever hangs, restart: setup() switches the motors off first.
  esp_task_wdt_init(CONTROL_WATCHDOG_S, true);
  // Core 1 (Wi-Fi runs on core 0), above the Arduino loop task (priority 1) so micro-ROS can't stall it.
  xTaskCreatePinnedToCore(controlTask, "base_ctrl", 4096, nullptr, 5, nullptr, 1);
  return true;
}
