// Per-robot settings, stored in the ESP32's flash (NVS) so every robot can run the same firmware image.
// Set them over USB serial (115200 baud), type "help". They survive re-flashing. Anything not set on the robot uses
// the defaults from config.h and (optional) secrets.h.
#pragma once
#include <stdint.h>

struct RobotSettings {
  char name[21];        // ROS namespace and frame prefix: /<name>/cmd_vel, <name>/odom ...
  char ssid[33];
  char pass[65];
  uint8_t agent_ip[4];
  uint16_t agent_port;
  int enc_a[4], enc_b[4], enc_sign[4];  // wheel order W1 FL, W2 FR, W3 RR, W4 RL
  float counts;         // encoder counts per wheel revolution (4x decoding)
  float trim;           // left/right drift correction: right wheels cover (1 + trim), left (1 - trim) times the distance
  float track;          // effective half_lx + half_ly in metres (turn-rate calibration)
  char ota_pass[65];    // password for updates over Wi-Fi, empty = off
  float speed;          // max linear speed, m/s
  float turn;           // max turn rate, rad/s
  float accel;          // acceleration limit, m/s^2
};

extern RobotSettings robot;

void settingsLoad();
// False if an encoder pin is used twice. The motors stay off then, so a wheel never runs without feedback.
bool settingsPinsOk();
// Runs one serial command line. Returns false if it is not a settings command.
bool settingsCommand(const char *line);
void settingsHelp();
