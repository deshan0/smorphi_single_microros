// Smorphi Single micro-ROS firmware.
//   sub  /<ns>/cmd_vel    geometry_msgs/Twist            (best effort; works with reliable publishers too)
//   pub  /<ns>/odom       nav_msgs/Odometry              (reliable: ~700 bytes > 512-byte UDP MTU needs fragmentation)
//   pub  /<ns>/wheel_vel  std_msgs/Float32MultiArray     (best effort) [target x4, measured x4, pwm x4], wheel order FL FR RR RL
// Motor control runs in its own task (base_controller.cpp); this file only does micro-ROS.
// Connection state machine: wait for agent -> create entities -> run -> on loss destroy and wait again.
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <string.h>

#include "base_controller.h"
#include "config.h"
#include "secrets.h"

#define RCCHECK(fn) { if ((fn) != RCL_RET_OK) return false; }
#define IGNORE(fn)  { if ((fn) != RCL_RET_OK) {} }

static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rcl_subscription_t cmd_sub;
static rcl_publisher_t odom_pub;
static rcl_publisher_t wheel_pub;
static rclc_executor_t executor;

static geometry_msgs__msg__Twist cmd_msg;
static nav_msgs__msg__Odometry odom_msg;
static std_msgs__msg__Float32MultiArray wheel_msg;
static float wheel_data[12];

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static AgentState agent_state = WAITING_AGENT;

static void cmdCallback(const void *msgin) {
  const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *)msgin;
  baseSetCommand((float)m->linear.x, (float)m->linear.y, (float)m->angular.z);
}

static void setString(rosidl_runtime_c__String *s, const char *text) {
  s->data = (char *)text;
  s->size = strlen(text);
  s->capacity = s->size + 1;
}

static void initMessages() {
  memset(&odom_msg, 0, sizeof(odom_msg));
  setString(&odom_msg.header.frame_id, ODOM_FRAME_ID);
  setString(&odom_msg.child_frame_id, BASE_FRAME_ID);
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
}

static bool createEntities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "smorphi", ROBOT_NAMESPACE, &support));
  RCCHECK(rclc_subscription_init_best_effort(&cmd_sub, &node,
                                             ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
  RCCHECK(rclc_publisher_init_default(&odom_pub, &node,
                                      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
  RCCHECK(rclc_publisher_init_best_effort(&wheel_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_vel"));
  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg, &cmdCallback, ON_NEW_DATA));
  rmw_uros_sync_session(1000);  // timestamps in ROS time
  return true;
}

static void destroyEntities() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  IGNORE(rcl_publisher_fini(&odom_pub, &node));
  IGNORE(rcl_publisher_fini(&wheel_pub, &node));
  IGNORE(rcl_subscription_fini(&cmd_sub, &node));
  IGNORE(rclc_executor_fini(&executor));
  IGNORE(rcl_node_fini(&node));
  IGNORE(rclc_support_fini(&support));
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
  IGNORE(rcl_publish(&odom_pub, &odom_msg, NULL));

  for (int w = 0; w < 4; w++) {
    wheel_data[w] = s.target[w];
    wheel_data[4 + w] = s.measured[w];
    wheel_data[8 + w] = (float)s.pwm[w];
  }
  IGNORE(rcl_publish(&wheel_pub, &wheel_msg, NULL));
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("Smorphi micro-ROS firmware starting");

  if (!baseBegin()) {
    Serial.println("ERROR: motor shield (PCA9685 @ 0x60) not found");
    while (true) delay(1000);
  }

  IPAddress agent_ip(AGENT_IP);
  char ssid[] = WIFI_SSID;
  char psk[] = WIFI_PASSWORD;
  set_microros_wifi_transports(ssid, psk, agent_ip, AGENT_PORT);
  initMessages();
  Serial.println("Wi-Fi connected, waiting for micro-ROS agent...");
}

void loop() {
  static uint32_t last_check = 0, last_pub = 0, last_sync = 0;
  uint32_t now = millis();

  switch (agent_state) {
    case WAITING_AGENT:
      if (now - last_check > 500) {
        last_check = now;
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) agent_state = AGENT_AVAILABLE;
      }
      break;

    case AGENT_AVAILABLE:
      if (createEntities()) {
        agent_state = AGENT_CONNECTED;
        baseSetEnabled(true);
        last_check = last_pub = last_sync = now;
        Serial.println("Agent connected: /" ROBOT_NAMESPACE "/cmd_vel, /" ROBOT_NAMESPACE "/odom, /" ROBOT_NAMESPACE "/wheel_vel");
      } else {
        destroyEntities();
        agent_state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      if (now - last_check > 500) {
        last_check = now;
        if (rmw_uros_ping_agent(100, 2) != RMW_RET_OK) {
          agent_state = AGENT_DISCONNECTED;
          break;
        }
      }
      if (now - last_sync > 60000) {
        last_sync = now;
        rmw_uros_sync_session(100);
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      if (now - last_pub >= ODOM_PERIOD_MS) {
        last_pub = now;
        publishState();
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
