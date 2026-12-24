// Robot-specific values, selected by a board profile (build flag in platformio.ini).
#pragma once

#define FIRMWARE_VERSION "0.2.0"

// ---------------- ROS naming ----------------
// Default robot name. With several robots, give each its own over serial: "name smorphi1" (see settings.h).
#define ROBOT_NAMESPACE    "real"

// ---------------- Board profiles ----------------
#if defined(BOARD_V2_8)
// Encoder pins and signs are defaults; a robot wired differently overrides them with the serial command "enc".
// Wheel order everywhere: W1 FL, W2 FR, W3 RR, W4 RL (see README)
// Wired as in Wefaa's guide: front-left on UART2 (GPIO 16/17).
static const int ENC_A[4]    = {16, 18, 23, 26};
static const int ENC_B[4]    = {17, 19, 25, 27};
static const int ENC_SIGN[4] = {-1, +1, +1, -1};
static const int MOTOR_PORT[4] = {1, 2, 3, 4};   // Adafruit Motor Shield V2 (PCA9685 @ 0x60)

#define I2C_SDA            21
#define I2C_SCL            22
#define COUNTS_PER_REV     1093.0f   // default, per robot: serial command "counts". 10-revolution test: W2 1092.3, W3 1093.4
#define WHEEL_RADIUS       0.030f    // m
#define HALF_LX            0.035f    // m, half of front-back wheel distance (70 mm centre-to-centre)
#define HALF_LY            0.065f    // m, half of left-right wheel distance (130 mm centre-to-centre)

// Motor model, measured with the calibration tool (docs/calibration/2026-12-24_*). PWM = raw setSpeed 0-255.
// Steady state, all wheels within ~3%: PWM ~= MOTOR_PWM_PER_RAD * |w| + MOTOR_PWM_OFFSET (w in rad/s)
#define MOTOR_PWM_PER_RAD  23.0f     // PWM per rad/s (feed-forward slope)
#define MOTOR_PWM_OFFSET   11.0f     // PWM at the line's zero crossing
#define MOTOR_PWM_START    70        // lowest PWM that starts every wheel from rest (measured 54-68)
#define MOTOR_PWM_MIN_RUN  26        // lowest PWM that keeps every wheel turning (measured 22-26)
#define MAX_WHEEL_RAD_S    10.0f     // usable limit; PWM 255 gives ~10.5 rad/s (~0.32 m/s at the wheel)
#define MIN_WHEEL_RAD_S    0.7f      // slowest steady wheel speed (PWM 26); below it the wheel moves in short bursts
#else
#error "No board profile selected. Add e.g. -D BOARD_V2_8 to build_flags."
#endif

// ---------------- Control (same for all boards) ----------------
#define CONTROL_PERIOD_MS  20        // wheel PID + odometry at 50 Hz
#define ODOM_PERIOD_MS     50        // publish /odom and /wheel_vel at 20 Hz
#define STATUS_PERIOD_MS   1000      // publish /status
#define CMD_TIMEOUT_MS     500       // stop if no cmd_vel for this long
#define CONTROL_WATCHDOG_S 2         // restart if the control task hangs this long
#define UPDATE_WATCHDOG_S  15        // the same during a Wi-Fi update: flash erases stall both cores
#define PUBLISH_TIMEOUT_MS 10        // longest wait for an odometry acknowledgement
#define PING_FAILURES_MAX  3         // failed agent pings (one per 0.5 s, only while nothing else proves the agent alive) before reconnecting
#define PING_TIMEOUT_MS    300       // agent ping wait; a ping blocks the loop, so keep it short (below the 500 ms odometry timeout)
#define WHEEL_KP           8.0f      // PWM per (rad/s) of speed error
#define WHEEL_KI           40.0f     // PWM per rad of accumulated error
#define WHEEL_I_LIMIT      60.0f     // max integral contribution, PWM
#define SPEED_FILTER_ALPHA 0.4f      // low-pass on measured wheel speed (1 = no filter)
#define STALL_RAD_S        0.3f      // below this a wheel counts as stopped -> start kick
// Slow driving (below MIN_WHEEL_RAD_S): how far the wheel may lag behind or run ahead of the wanted angle
#define SLOW_LAG_START     0.02f     // lag that starts a burst, rad
#define SLOW_LAG_MAX       0.15f     // most lag kept, rad (limits the catch-up after a blocked wheel)
#define SLOW_LAG_MIN       0.50f     // most lead kept, rad
// Body command limits, defaults for the per-robot settings "speed", "turn" and "accel"
#define DEFAULT_SPEED      0.30f     // max linear speed, m/s
#define DEFAULT_TURN       3.0f      // max turn rate, rad/s
#define DEFAULT_ACCEL      0.6f      // acceleration, m/s^2 (slowing down may use twice this)
