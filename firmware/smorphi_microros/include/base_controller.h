// Base controller: runs as its own FreeRTOS task, independent of micro-ROS.
// Every CONTROL_PERIOD_MS: read encoders -> odometry -> cmd_vel (speed and acceleration limits) -> wheel PI -> motors.
// Safety: motors stop if no command for CMD_TIMEOUT_MS, when disabled (agent lost), while a stop is latched, or during a
// firmware update.
#pragma once
#include <stdint.h>

struct BaseState {
  float x, y, theta;       // pose in odom frame (m, m, rad)
  float vx, vy, wz;        // measured body velocity (m/s, m/s, rad/s)
  float target[4];         // wheel targets (rad/s)
  float measured[4];       // filtered wheel speeds (rad/s)
  int pwm[4];              // motor output (-255..255)
  uint32_t motor_errors;   // control cycles with a failed motor write (I2C)
};

bool baseBegin();                                  // motors, encoders, start task
void baseSetCommand(float vx, float vy, float wz); // from cmd_vel; refreshes the timeout
void baseSetEnabled(bool enabled);                 // false = stop and ignore commands
void baseSetStop(bool on);                         // latched stop for this robot (/<name>/stop)
void baseSetStopAll(bool on);                      // latched stop for all robots (/stop_all)
void baseGetState(BaseState *out);
const char *baseStopState();                       // latched stop: "no", "robot" or "all" ("all" wins)
// Before a firmware update: motors off, and they stay off until baseEndUpdate(). True once zero output has been
// written to all four motors. False (motor board not answering): don't update.
bool baseStartUpdate();
void baseEndUpdate();
