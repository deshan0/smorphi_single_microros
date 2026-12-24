// Smorphi Single micro-ROS firmware.
//   sub  /<ns>/cmd_vel    geometry_msgs/Twist            (best effort; works with reliable publishers too)
//   sub  /<ns>/stop       std_msgs/Bool                  latched stop for this robot (true = stop, false = release)
//   sub  /stop_all        std_msgs/Bool                  the same for every robot
//   pub  /<ns>/odom       nav_msgs/Odometry              (reliable: ~700 bytes > 512-byte UDP MTU needs fragmentation)
//   pub  /<ns>/wheel_vel  std_msgs/Float32MultiArray     (best effort) [target x4, measured x4, pwm x4], wheel order FL FR RR RL
//   pub  /<ns>/status     diagnostic_msgs/DiagnosticStatus (best effort, 1 Hz) health: see publishStatus()
// Motor control runs in its own task (base_controller.cpp); this file only does micro-ROS. Wi-Fi updates: ota.cpp.
// <ns> is the robot name, set per robot over USB serial (settings.h).
// Connection state machine: wait for Wi-Fi and agent -> create entities -> run -> on loss destroy and wait again.
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <diagnostic_msgs/msg/diagnostic_status.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <string.h>
#include <esp_mac.h>

#include "base_controller.h"
#include "config.h"
#include "motors.h"
#include "ota.h"
#include "settings.h"

#define RCCHECK(fn) { if ((fn) != RCL_RET_OK) return false; }
#define IGNORE(fn)  { if ((fn) != RCL_RET_OK) {} }

static rclc_support_t support;
static rcl_init_options_t init_options;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rcl_subscription_t cmd_sub, stop_sub, stop_all_sub;
static rcl_publisher_t odom_pub;
static rcl_publisher_t wheel_pub;
static rcl_publisher_t status_pub;
static rclc_executor_t executor;

static geometry_msgs__msg__Twist cmd_msg;
static nav_msgs__msg__Odometry odom_msg;
static std_msgs__msg__Float32MultiArray wheel_msg;
static std_msgs__msg__Bool stop_msg, stop_all_msg;
static float wheel_data[12];
static const char *STATUS_KEYS[] = {"firmware", "stop", "motor_errors", "wifi_dbm", "uptime_s", "motors"};
static const int STATUS_VALUES = 6;
static diagnostic_msgs__msg__DiagnosticStatus status_msg;
static diagnostic_msgs__msg__KeyValue status_values[STATUS_VALUES];
static char status_text[STATUS_VALUES][16], mac_text[18];
static uint32_t motor_error_ms = 0;  // millis() when the motor error count last rose, 0 = never
static char odom_frame[32], base_frame[32];
static bool time_synced = false;
static int ping_failures = 0;
static uint32_t last_proof = 0;  // millis() of the last sign that the agent is alive (acked odom, command, ping)

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static AgentState agent_state = WAITING_AGENT;

static void cmdCallback(const void *msgin) {
  const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *)msgin;
  baseSetCommand((float)m->linear.x, (float)m->linear.y, (float)m->angular.z);
  last_proof = millis();
}

static void stopCallback(const void *msgin) {
  baseSetStop(((const std_msgs__msg__Bool *)msgin)->data);
  last_proof = millis();
}
static void stopAllCallback(const void *msgin) {
  baseSetStopAll(((const std_msgs__msg__Bool *)msgin)->data);
  last_proof = millis();
}

static void setString(rosidl_runtime_c__String *s, const char *text) {
  s->data = (char *)text;
  s->size = strlen(text);
  s->capacity = s->size + 1;
}

static void initMessages() {
  memset(&odom_msg, 0, sizeof(odom_msg));
  snprintf(odom_frame, sizeof(odom_frame), "%s/odom", robot.name);
  snprintf(base_frame, sizeof(base_frame), "%s/base_link", robot.name);
  setString(&odom_msg.header.frame_id, odom_frame);
  setString(&odom_msg.child_frame_id, base_frame);
  // Diagonal covariances: x, y, (z, roll, pitch unused -> large), yaw.
  const double pose_cov[6] = {0.01, 0.01, 1e6, 1e6, 1e6, 0.05};
  const double twist_cov[6] = {0.01, 0.01, 1e6, 1e6, 1e6, 0.05};
  for (int i = 0; i < 6; i++) {
    odom_msg.pose.covariance[i * 7] = pose_cov[i];
    odom_msg.twist.covariance[i * 7] = twist_cov[i];
  }

  memset(&wheel_msg, 0, sizeof(wheel_msg));
  wheel_msg.data.data = wheel_data;
  wheel_msg.data.size = 12;
  wheel_msg.data.capacity = 12;

  memset(&status_msg, 0, sizeof(status_msg));
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  snprintf(mac_text, sizeof(mac_text), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  setString(&status_msg.name, robot.name);
  setString(&status_msg.hardware_id, mac_text);
  for (int i = 0; i < STATUS_VALUES; i++) setString(&status_values[i].key, STATUS_KEYS[i]);
  status_msg.values.data = status_values;
  status_msg.values.size = STATUS_VALUES;
  status_msg.values.capacity = STATUS_VALUES;
}

// The agent tells robots apart by this key, so it must differ per robot: use the chip's unique MAC address.
static uint32_t clientKey() {
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  return ((uint32_t)mac[2] << 24) | ((uint32_t)mac[3] << 16) | ((uint32_t)mac[4] << 8) | mac[5];
}

static bool createEntities() {
  allocator = rcl_get_default_allocator();
  init_options = rcl_get_zero_initialized_init_options();
  RCCHECK(rcl_init_options_init(&init_options, allocator));
  RCCHECK(rmw_uros_options_set_client_key(clientKey(), rcl_init_options_get_rmw_init_options(&init_options)));
  RCCHECK(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));
  RCCHECK(rclc_node_init_default(&node, "smorphi", robot.name, &support));
  RCCHECK(rclc_subscription_init_best_effort(&cmd_sub, &node,
                                             ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
  RCCHECK(rclc_subscription_init_default(&stop_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "stop"));
  RCCHECK(rclc_subscription_init_default(&stop_all_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
                                         "/stop_all"));
  RCCHECK(rclc_publisher_init_default(&odom_pub, &node,
                                      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
  // Default is to wait up to 1 s for the agent's acknowledgement. Losing an odometry message is better than that.
  RCCHECK(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&odom_pub), PUBLISH_TIMEOUT_MS));
  RCCHECK(rclc_publisher_init_best_effort(&wheel_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_vel"));
  // Must fit in one 512-byte packet: at most 300 bytes of message, even with every value buffer full.
  RCCHECK(rclc_publisher_init_best_effort(
      &status_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs, msg, DiagnosticStatus), "status"));
  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg, &cmdCallback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &stop_sub, &stop_msg, &stopCallback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &stop_all_sub, &stop_all_msg, &stopAllCallback, ON_NEW_DATA));
  time_synced = rmw_uros_sync_session(1000) == RMW_RET_OK;  // timestamps in ROS time
  return true;
}

static void destroyEntities() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  IGNORE(rcl_publisher_fini(&odom_pub, &node));
  IGNORE(rcl_publisher_fini(&wheel_pub, &node));
  IGNORE(rcl_publisher_fini(&status_pub, &node));
  IGNORE(rcl_subscription_fini(&cmd_sub, &node));
  IGNORE(rcl_subscription_fini(&stop_sub, &node));
  IGNORE(rcl_subscription_fini(&stop_all_sub, &node));
  IGNORE(rclc_executor_fini(&executor));
  IGNORE(rcl_node_fini(&node));
  IGNORE(rclc_support_fini(&support));
  IGNORE(rcl_init_options_fini(&init_options));
}

static void publishState() {
  BaseState s;
  baseGetState(&s);

  int64_t ns = rmw_uros_epoch_nanos();
  odom_msg.header.stamp.sec = (int32_t)(ns / 1000000000LL);
  odom_msg.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);
  odom_msg.pose.pose.position.x = s.x;
  odom_msg.pose.pose.position.y = s.y;
  odom_msg.pose.pose.orientation.z = sinf(s.theta * 0.5f);
  odom_msg.pose.pose.orientation.w = cosf(s.theta * 0.5f);
  odom_msg.twist.twist.linear.x = s.vx;
  odom_msg.twist.twist.linear.y = s.vy;
  odom_msg.twist.twist.angular.z = s.wz;
  // Never send 1970 timestamps. RCL_RET_OK on this reliable publisher means the agent acknowledged it.
  if (time_synced && rcl_publish(&odom_pub, &odom_msg, NULL) == RCL_RET_OK) last_proof = millis();

  for (int w = 0; w < 4; w++) {
    wheel_data[w] = s.target[w];
    wheel_data[4 + w] = s.measured[w];
    wheel_data[8 + w] = (float)s.pwm[w];
  }
  IGNORE(rcl_publish(&wheel_pub, &wheel_msg, NULL));
}

static void publishStatus() {
  BaseState s;
  baseGetState(&s);
  const char *stop = baseStopState();
  bool stopped = strcmp(stop, "no") != 0, pins_ok = settingsPinsOk();
  bool errors = motor_error_ms && millis() - motor_error_ms < 5000;

  status_msg.level = (stopped || errors || !pins_ok) ? (uint8_t)diagnostic_msgs__msg__DiagnosticStatus__WARN
                                                    : (uint8_t)diagnostic_msgs__msg__DiagnosticStatus__OK;
  setString(&status_msg.message, !pins_ok ? "shared encoder pin" : errors ? "motor errors" : stopped ? "stopped" : "ok");
  strlcpy(status_text[0], FIRMWARE_VERSION, sizeof(status_text[0]));
  strlcpy(status_text[1], stop, sizeof(status_text[1]));
  snprintf(status_text[2], sizeof(status_text[2]), "%u", (unsigned)s.motor_errors);
  snprintf(status_text[3], sizeof(status_text[3]), "%d", (int)WiFi.RSSI());
  snprintf(status_text[4], sizeof(status_text[4]), "%u", (unsigned)(esp_timer_get_time() / 1000000));
  // "off": cmd_vel is not driving the motors (stop active or shared encoder pin).
  strlcpy(status_text[5], pins_ok && !stopped ? "on" : "off", sizeof(status_text[5]));
  for (int i = 0; i < STATUS_VALUES; i++) setString(&status_values[i].value, status_text[i]);
  IGNORE(rcl_publish(&status_pub, &status_msg, NULL));
}

// ---------------- Wi-Fi ----------------
static void wifiConnect() {
  WiFi.disconnect();
  WiFi.begin(robot.ssid, robot.pass);
  WiFi.setSleep(false);  // power saving delays incoming cmd_vel
}

static void networkBegin() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(robot.name);
  static struct micro_ros_agent_locator locator;
  locator.address = IPAddress(robot.agent_ip[0], robot.agent_ip[1], robot.agent_ip[2], robot.agent_ip[3]);
  locator.port = robot.agent_port;
  rmw_uros_set_custom_transport(false, &locator, platformio_transport_open, platformio_transport_close,
                                platformio_transport_write, platformio_transport_read);
  if (robot.ssid[0])
    wifiConnect();
  else
    Serial.println("No Wi-Fi configured: use 'ssid', 'pass' and 'agent', then 'reboot' (see 'help')");
}

static bool wifiReady() {
  static bool was_up = false;
  static uint32_t last_try = 0;
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !was_up)
    Serial.printf("Wi-Fi connected (%s), waiting for micro-ROS agent...\n", WiFi.localIP().toString().c_str());
  if (up) {
    last_try = millis();
  } else if (robot.ssid[0] && millis() - last_try > 15000) {
    last_try = millis();
    Serial.printf("Wi-Fi '%s' not connected, trying again...\n", robot.ssid);
    wifiConnect();
  }
  was_up = up;
  return up;
}

// ---------------- Serial console ----------------
static void serialConsole() {
  static char line[128];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (n < sizeof(line) - 1) line[n++] = c;
      continue;
    }
    line[n] = 0;
    if (n > 0 && !settingsCommand(line)) Serial.println("unknown command, type 'help'");
    n = 0;
  }
}

static void reportMotorErrors() {
  static uint32_t reported = 0, seen = 0, last = 0;
  BaseState s;
  baseGetState(&s);
  if (s.motor_errors != seen) motor_error_ms = millis();
  seen = s.motor_errors;
  if (millis() - last < 2000) return;
  last = millis();
  if (s.motor_errors != reported) Serial.printf("WARNING: %u failed motor writes (I2C)\n", (unsigned)(s.motor_errors - reported));
  reported = s.motor_errors;
}

void setup() {
  // Motors first: after a crash or reset the motor chip still holds its last output.
  bool motors_ok = motorsBegin();
  Serial.begin(115200);
  settingsLoad();
  Serial.printf("\nSmorphi micro-ROS firmware %s, robot '%s' (type 'help' for settings)\n", FIRMWARE_VERSION, robot.name);
  if (!settingsPinsOk()) Serial.println("WARNING: an encoder pin is used twice, the motors stay off (see 'show')");

  while (!motors_ok || !baseBegin()) {
    Serial.println("ERROR: motor shield (PCA9685 @ 0x60) not found, retrying");
    for (int i = 0; i < 100; i++) {
      serialConsole();
      delay(10);
    }
    motors_ok = motorsBegin();
  }
  initMessages();
  networkBegin();
  otaSetup();
}

void loop() {
  static uint32_t last_check = 0, last_pub = 0, last_sync = 0, last_status = 0;
  // After a failed update the session has stood still and may hold old commands: start a new one.
  if (otaHandle() && agent_state == AGENT_CONNECTED) agent_state = AGENT_DISCONNECTED;
  serialConsole();
  reportMotorErrors();
  uint32_t now = millis();

  switch (agent_state) {
    case WAITING_AGENT:
      if (wifiReady() && now - last_check > 500) {
        last_check = now;
        if (rmw_uros_ping_agent(PING_TIMEOUT_MS, 1) == RMW_RET_OK) agent_state = AGENT_AVAILABLE;
      }
      break;

    case AGENT_AVAILABLE:
      if (createEntities()) {
        agent_state = AGENT_CONNECTED;
        baseSetEnabled(settingsPinsOk());
        last_check = last_pub = last_sync = now;
        last_proof = millis();
        ping_failures = 0;
        Serial.printf("Agent connected: /%s/cmd_vel, /%s/odom, /%s/wheel_vel\n", robot.name, robot.name, robot.name);
      } else {
        destroyEntities();
        agent_state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      if (now - last_check > 500) {
        last_check = now;
        // Odometry acks and commands already prove the agent is alive: no ping then (a ping blocks the loop).
        if (millis() - last_proof < 500) {
          ping_failures = 0;
        } else {
          // One lost ping is normal on Wi-Fi. Commands time out by themselves (CMD_TIMEOUT_MS).
          bool ok = rmw_uros_ping_agent(PING_TIMEOUT_MS, 1) == RMW_RET_OK;
          if (ok) last_proof = millis();
          ping_failures = ok ? 0 : ping_failures + 1;
        }
        if (ping_failures >= PING_FAILURES_MAX) {
          agent_state = AGENT_DISCONNECTED;
          break;
        }
      }
      if (now - last_sync > (time_synced ? 60000 : 1000)) {
        last_sync = now;
        if (rmw_uros_sync_session(100) == RMW_RET_OK) time_synced = true;
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      if (now - last_pub >= ODOM_PERIOD_MS) {
        last_pub = now;
        publishState();
      }
      if (now - last_status >= STATUS_PERIOD_MS) {
        last_status = now;
        publishStatus();
      }
      break;

    case AGENT_DISCONNECTED:
      baseSetEnabled(false);  // motors stop immediately
      destroyEntities();
      agent_state = WAITING_AGENT;
      Serial.println("Agent lost: motors stopped, waiting for agent...");
      break;
  }
  delay(1);
}
