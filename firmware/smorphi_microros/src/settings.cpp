#include "settings.h"

#include <Arduino.h>
#include <Preferences.h>

#include "config.h"
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif
#ifndef AGENT_IP
#define AGENT_IP 0, 0, 0, 0
#endif
#ifndef AGENT_PORT
#define AGENT_PORT 8888
#endif

RobotSettings robot;
static Preferences nvs;
static const char *NVS_SPACE = "smorphi";

static void loadString(const char *key, char *out, size_t size, const char *fallback) {
  strlcpy(out, nvs.isKey(key) ? nvs.getString(key).c_str() : fallback, size);
}

void settingsLoad() {
  const uint8_t ip[4] = {AGENT_IP};
  nvs.begin(NVS_SPACE, false);
  loadString("name", robot.name, sizeof(robot.name), ROBOT_NAMESPACE);
  loadString("ssid", robot.ssid, sizeof(robot.ssid), WIFI_SSID);
  loadString("pass", robot.pass, sizeof(robot.pass), WIFI_PASSWORD);
  memcpy(robot.agent_ip, ip, 4);
  if (nvs.isKey("ip")) nvs.getBytes("ip", robot.agent_ip, 4);
  robot.agent_port = nvs.getUShort("port", AGENT_PORT);
  for (int w = 0; w < 4; w++) {
    int8_t e[3] = {(int8_t)ENC_A[w], (int8_t)ENC_B[w], (int8_t)ENC_SIGN[w]};
    char key[5] = {'e', 'n', 'c', (char)('1' + w), 0};
    if (nvs.isKey(key)) nvs.getBytes(key, e, 3);
    robot.enc_a[w] = e[0];
    robot.enc_b[w] = e[1];
    robot.enc_sign[w] = e[2];
  }
  robot.counts = nvs.getFloat("counts", COUNTS_PER_REV);
  robot.trim = nvs.getFloat("trim", 0.0f);
  robot.track = nvs.getFloat("track", HALF_LX + HALF_LY);
  loadString("ota", robot.ota_pass, sizeof(robot.ota_pass), "");
  robot.speed = nvs.getFloat("speed", DEFAULT_SPEED);
  robot.turn = nvs.getFloat("turn", DEFAULT_TURN);
  robot.accel = nvs.getFloat("accel", DEFAULT_ACCEL);
  nvs.end();
}

static bool validName(const char *s) {
  size_t n = strlen(s);
  if (n < 1 || n >= sizeof(robot.name) || !(s[0] >= 'a' && s[0] <= 'z') || s[n - 1] == '_' || strstr(s, "__")) return false;
  for (; *s; s++)
    if (!((*s >= 'a' && *s <= 'z') || (*s >= '0' && *s <= '9') || *s == '_')) return false;
  return true;
}

static bool validEncoderPin(int p) {  // broken-out pins with pull-ups; 21/22 are I2C
  for (int ok : {4, 5, 16, 17, 18, 19, 23, 25, 26, 27})
    if (p == ok) return true;
  return false;
}

// Finds a pin used twice among the 8 encoder pins (a = wheels 1-4, then b = wheels 1-4).
static bool pinClash(const int *a, const int *b, int *pin, int *wheel, int *other) {
  int p[8];
  for (int i = 0; i < 4; i++) {
    p[i] = a[i];
    p[i + 4] = b[i];
  }
  for (int i = 0; i < 8; i++)
    for (int j = i + 1; j < 8; j++)
      if (p[i] == p[j]) {
        *pin = p[i];
        *wheel = i % 4 + 1;
        *other = j % 4 + 1;
        return true;
      }
  return false;
}

bool settingsPinsOk() {
  int pin, wheel, other;
  return !pinClash(robot.enc_a, robot.enc_b, &pin, &wheel, &other);
}

// Prints a warning if pins clash. Returns true if they do.
static bool warnPins(const int *a, const int *b) {
  int pin, wheel, other;
  if (!pinClash(a, b, &pin, &wheel, &other)) return false;
  Serial.printf("WARNING: pin %d is also used by wheel %d, the motors stay off until this is fixed\n", pin, other);
  return true;
}

// Pins each wheel gets at the next boot: the saved value, else the config default. Call with nvs open.
static void savedPins(int *a, int *b) {
  for (int w = 0; w < 4; w++) {
    int8_t e[3] = {(int8_t)ENC_A[w], (int8_t)ENC_B[w], (int8_t)ENC_SIGN[w]};
    char key[5] = {'e', 'n', 'c', (char)('1' + w), 0};
    if (nvs.isKey(key)) nvs.getBytes(key, e, 3);
    a[w] = e[0];
    b[w] = e[1];
  }
}

static void show() {
  Serial.printf("firmware %s\n", FIRMWARE_VERSION);
  Serial.printf("name   %s\nssid   %s\npass   %s\nagent  %u.%u.%u.%u %u\n", robot.name, robot.ssid,
                robot.pass[0] ? "(set)" : "(empty)", robot.agent_ip[0], robot.agent_ip[1], robot.agent_ip[2],
                robot.agent_ip[3], robot.agent_port);
  for (int w = 0; w < 4; w++)
    Serial.printf("enc %d  %d %d %+d\n", w + 1, robot.enc_a[w], robot.enc_b[w], robot.enc_sign[w]);
  warnPins(robot.enc_a, robot.enc_b);
  Serial.printf("counts %.1f\ntrim   %.4f\ntrack  %.4f\n", robot.counts, robot.trim, robot.track);
  Serial.printf("ota    %s\n", robot.ota_pass[0] ? "(set)" : "(off)");
  Serial.printf("speed  %.2f\nturn   %.2f\naccel  %.2f\n", robot.speed, robot.turn, robot.accel);
}

void settingsHelp() {
  Serial.println(
      "Robot settings (saved on the robot; 'reboot' to apply):\n"
      "  show                     current settings\n"
      "  name <id>                robot name, e.g. smorphi1 (a-z 0-9 _): topics are /<id>/...\n"
      "  ssid <network>           2.4 GHz Wi-Fi name\n"
      "  pass <password>          Wi-Fi password\n"
      "  agent <ip> [port]        PC running the micro-ROS agent, e.g. agent 192.168.0.101 8888\n"
      "  enc <wheel> <A> <B> <s>  encoder pins and sign (1 or -1), wheel 1=FL 2=FR 3=RR 4=RL\n"
      "  counts <value>           encoder counts per wheel revolution, 900..1300\n"
      "  trim <value>             left/right drift correction, -0.05..0.05\n"
      "  track <metres>           effective half_lx + half_ly, 0.05..0.20\n"
      "  ota <password> | off     firmware update over Wi-Fi, password of 8 to 64 characters\n"
      "  speed <m/s>              max linear speed, 0.05..0.40\n"
      "  turn <rad/s>             max turn rate, 0.2..4.0\n"
      "  accel <m/s^2>            acceleration limit, 0.1..5 (slowing down may use twice this)\n"
      "  factory                  forget all saved settings\n"
      "  reboot");
}

bool settingsCommand(const char *line) {
  char cmd[9] = "";
  int used = 0;
  if (sscanf(line, "%8s%n", cmd, &used) != 1) return false;
  const char *arg = line + used;
  if (*arg == ' ') arg++;
  bool ok = true;

  if (!strcmp(cmd, "help")) { settingsHelp(); return true; }
  if (!strcmp(cmd, "show")) { show(); return true; }
  if (!strcmp(cmd, "reboot")) { ESP.restart(); return true; }

  nvs.begin(NVS_SPACE, false);
  if (!strcmp(cmd, "name")) {
    ok = validName(arg) && nvs.putString("name", arg) > 0;
  } else if (!strcmp(cmd, "ssid")) {
    ok = strlen(arg) > 0 && strlen(arg) < sizeof(robot.ssid) && nvs.putString("ssid", arg) > 0;
  } else if (!strcmp(cmd, "pass")) {
    ok = strlen(arg) < sizeof(robot.pass);
    if (ok) nvs.putString("pass", arg);  // may be empty (open network)
  } else if (!strcmp(cmd, "agent")) {
    unsigned a, b, c, d, port = 0;
    int n = sscanf(arg, "%u.%u.%u.%u %u", &a, &b, &c, &d, &port);
    ok = n >= 4 && a < 256 && b < 256 && c < 256 && d < 256 && (n == 4 || (port > 0 && port < 65536));
    if (ok) {
      uint8_t ip[4] = {(uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d};
      ok = nvs.putBytes("ip", ip, 4) == 4 && (n == 4 || nvs.putUShort("port", port) > 0);
    }
  } else if (!strcmp(cmd, "enc")) {
    int w, a, b, s;
    ok = sscanf(arg, "%d %d %d %d", &w, &a, &b, &s) == 4 && w >= 1 && w <= 4 && a != b && validEncoderPin(a) &&
         validEncoderPin(b) && (s == 1 || s == -1);
    if (ok) {
      int8_t e[3] = {(int8_t)a, (int8_t)b, (int8_t)s};
      char key[5] = {'e', 'n', 'c', (char)('0' + w), 0};
      ok = nvs.putBytes(key, e, 3) == 3;
      if (ok) {  // check the saved pins, not the boot-time ones: a swap is two commands
        int sa[4], sb[4];
        savedPins(sa, sb);
        warnPins(sa, sb);
      }
    }
  } else if (!strcmp(cmd, "counts")) {
    float v;
    ok = sscanf(arg, "%f", &v) == 1 && v >= 900 && v <= 1300 && nvs.putFloat("counts", v) > 0;
  } else if (!strcmp(cmd, "trim")) {
    float v;
    ok = sscanf(arg, "%f", &v) == 1 && v >= -0.05f && v <= 0.05f && nvs.putFloat("trim", v) > 0;
  } else if (!strcmp(cmd, "track")) {
    float v;
    ok = sscanf(arg, "%f", &v) == 1 && v >= 0.05f && v <= 0.20f && nvs.putFloat("track", v) > 0;
  } else if (!strcmp(cmd, "ota")) {
    if (!strcmp(arg, "off")) {
      if (nvs.isKey("ota")) ok = nvs.remove("ota");
    } else {
      ok = strlen(arg) >= 8 && strlen(arg) < sizeof(robot.ota_pass) && nvs.putString("ota", arg) > 0;
    }
  } else if (!strcmp(cmd, "speed")) {
    float v;
    ok = sscanf(arg, "%f", &v) == 1 && v >= 0.05f && v <= 0.40f && nvs.putFloat("speed", v) > 0;
  } else if (!strcmp(cmd, "turn")) {
    float v;
    ok = sscanf(arg, "%f", &v) == 1 && v >= 0.2f && v <= 4.0f && nvs.putFloat("turn", v) > 0;
  } else if (!strcmp(cmd, "accel")) {
    float v;
    ok = sscanf(arg, "%f", &v) == 1 && v >= 0.1f && v <= 5.0f && nvs.putFloat("accel", v) > 0;
  } else if (!strcmp(cmd, "factory")) {
    ok = nvs.clear();
  } else {
    nvs.end();
    return false;
  }
  nvs.end();
  Serial.println(ok ? "saved, type 'reboot' to apply" : "invalid value, nothing saved (type 'help')");
  return true;
}
