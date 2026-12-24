// Motor speed calibration for Smorphi Single.
//
// LIFT THE ROBOT SO ALL FOUR WHEELS SPIN FREELY before running motor tests.
// Send any key during a test to abort it and stop the motors.
//
// Commands (115200 baud, end with Enter):
//   e        live encoder counts (hand-turn wheels to check signs), any key stops
//   d        direction test: each wheel FORWARD at PWM 80 for 1 s
//   b        deadband test: ramp PWM up then down, all wheels, both directions
//   c        speed curve: PWM 30..255, all wheels, both directions (CSV output)
//   r1..r4   10-revolution test for one wheel (refines counts per revolution)
//   a        run d, b and c in a row
//   s        stop all motors
//   help     per-robot settings (name, Wi-Fi, encoder pins ...), saved on the robot for the main firmware too
//
// PWM is the raw Adafruit Motor Shield value, setSpeed(0..255).
// Wheel order everywhere: W1 FL, W2 FR, W3 RR, W4 RL (see README).

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MotorShield.h>
#include "soc/gpio_reg.h"

#include "config.h"
#include "settings.h"

static const char *WHEEL_NAME[4] = {"W1_FL", "W2_FR", "W3_RR", "W4_RL"};

static Adafruit_MotorShield shield(0x60);
static Adafruit_DCMotor *motor[4];

// ---------------- Encoders (4x quadrature, CHANGE interrupts) ----------------
static volatile int32_t enc_raw[4];
static volatile uint8_t enc_state[4];
static const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static inline uint8_t readAB(int w) {
  uint32_t in = REG_READ(GPIO_IN_REG);  // all encoder pins are < 32
  return (((in >> robot.enc_a[w]) & 1) << 1) | ((in >> robot.enc_b[w]) & 1);
}

template <int W>
static void IRAM_ATTR encIsr() {
  uint8_t s = readAB(W);
  enc_raw[W] += QDEC[(enc_state[W] << 2) | s];
  enc_state[W] = s;
}

static void encodersBegin() {
  void (*isr[4])() = {encIsr<0>, encIsr<1>, encIsr<2>, encIsr<3>};
  for (int w = 0; w < 4; w++) {
    pinMode(robot.enc_a[w], INPUT_PULLUP);
    pinMode(robot.enc_b[w], INPUT_PULLUP);
    enc_state[w] = readAB(w);
    attachInterrupt(digitalPinToInterrupt(robot.enc_a[w]), isr[w], CHANGE);
    attachInterrupt(digitalPinToInterrupt(robot.enc_b[w]), isr[w], CHANGE);
  }
}

// Sign-corrected counts: robot-forward rotation is positive for every wheel.
static void readCounts(int32_t out[4]) {
  noInterrupts();
  for (int w = 0; w < 4; w++) out[w] = enc_raw[w] * robot.enc_sign[w];
  interrupts();
}

static float countsToRad(float counts) { return counts * 2.0f * PI / robot.counts; }

// ---------------- Motors ----------------
// pwm > 0 = FORWARD, pwm < 0 = BACKWARD (Wefaa library: FORWARD = robot forward)
static void setWheel(int w, int pwm) {
  pwm = constrain(pwm, -255, 255);
  motor[w]->setSpeed(abs(pwm));
  motor[w]->run(pwm > 0 ? FORWARD : (pwm < 0 ? BACKWARD : RELEASE));
}

static void setAll(int pwm) {
  for (int w = 0; w < 4; w++) setWheel(w, pwm);
}

static void stopAll() { setAll(0); }

// Returns true if the user pressed a key (abort request).
static bool aborted() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    stopAll();
    Serial.println("# ABORTED, motors stopped");
    return true;
  }
  return false;
}

// Wait ms while watching for abort.
static bool waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (aborted()) return false;
    delay(5);
  }
  return true;
}

// Measure wheel speeds (rad/s, sign-corrected) over a window.
static bool measure(uint32_t window_ms, float rad_s[4]) {
  int32_t c0[4], c1[4];
  readCounts(c0);
  uint32_t t0 = micros();
  if (!waitMs(window_ms)) return false;
  readCounts(c1);
  float dt = (micros() - t0) * 1e-6f;
  for (int w = 0; w < 4; w++) rad_s[w] = countsToRad((float)(c1[w] - c0[w])) / dt;
  return true;
}

// ---------------- Tests ----------------
static void testEncoders() {
  Serial.println("# Live encoder counts (sign-corrected). Turn wheels forward by hand: all should go up.");
  Serial.println("# Any key to stop.");
  while (!Serial.available()) {
    int32_t c[4];
    readCounts(c);
    Serial.printf("%s=%7ld  %s=%7ld  %s=%7ld  %s=%7ld\n", WHEEL_NAME[0], (long)c[0], WHEEL_NAME[1],
                  (long)c[1], WHEEL_NAME[2], (long)c[2], WHEEL_NAME[3], (long)c[3]);
    delay(200);
  }
  while (Serial.available()) Serial.read();
}

static bool testDirection() {
  Serial.println("# DIRECTION: each wheel FORWARD, PWM 80, 1 s. Expect positive counts for all.");
  for (int w = 0; w < 4; w++) {
    int32_t c0[4], c1[4];
    readCounts(c0);
    setWheel(w, 80);
    if (!waitMs(1000)) return false;
    stopAll();
    if (!waitMs(400)) return false;
    readCounts(c1);
    Serial.printf("dir,%s,own=%ld", WHEEL_NAME[w], (long)(c1[w] - c0[w]));
    for (int o = 0; o < 4; o++)
      if (o != w) Serial.printf(",%s=%ld", WHEEL_NAME[o], (long)(c1[o] - c0[o]));
    Serial.printf(",result=%s\n", (c1[w] - c0[w]) > 50 ? "OK" : ((c1[w] - c0[w]) < -50 ? "REVERSED" : "NO_MOTION"));
  }
  return true;
}

// Ramp up to find the start PWM, then down to find the stop PWM, per wheel.
static bool testDeadband() {
  const float MOVING = 0.5f;  // rad/s threshold for "turning"
  const int STEP_MS = 250, PWM_MAX = 120;
  Serial.println("# DEADBAND: start = lowest PWM that starts the wheel (ramp up),");
  Serial.println("#           stop  = lowest PWM that keeps it turning (ramp down).");
  for (int dir = 1; dir >= -1; dir -= 2) {
    int start_pwm[4] = {-1, -1, -1, -1}, stop_pwm[4] = {-1, -1, -1, -1};
    float rad[4];
    for (int pwm = 0; pwm <= PWM_MAX; pwm += 2) {
      setAll(dir * pwm);
      if (!measure(STEP_MS, rad)) return false;
      for (int w = 0; w < 4; w++)
        if (start_pwm[w] < 0 && fabsf(rad[w]) > MOVING) start_pwm[w] = pwm;
    }
    for (int pwm = PWM_MAX; pwm >= 0; pwm -= 2) {
      setAll(dir * pwm);
      if (!measure(STEP_MS, rad)) return false;
      for (int w = 0; w < 4; w++)
        if (fabsf(rad[w]) > MOVING) stop_pwm[w] = pwm;
    }
    stopAll();
    for (int w = 0; w < 4; w++)
      Serial.printf("deadband,%s,%s,start=%d,stop=%d\n", WHEEL_NAME[w], dir > 0 ? "FWD" : "BWD",
                    start_pwm[w], stop_pwm[w]);
    if (!waitMs(800)) return false;
  }
  return true;
}

static bool testCurve() {
  Serial.println("# CURVE: steady wheel speed (rad/s, sign-corrected) vs PWM. Settle 0.7 s, measure 1 s.");
  Serial.println("curve_header,dir,pwm,W1_FL,W2_FR,W3_RR,W4_RL");
  for (int dir = 1; dir >= -1; dir -= 2) {
    for (int pwm = 30; pwm <= 255; pwm = (pwm == 240) ? 255 : pwm + 15) {
      setAll(dir * pwm);
      if (!waitMs(700)) return false;
      float rad[4];
      if (!measure(1000, rad)) return false;
      Serial.printf("curve,%s,%d,%.3f,%.3f,%.3f,%.3f\n", dir > 0 ? "FWD" : "BWD", pwm, rad[0], rad[1],
                    rad[2], rad[3]);
      if (pwm == 255) break;
    }
    stopAll();
    if (!waitMs(1000)) return false;
  }
  return true;
}

// Drive one wheel slowly for 10 revolutions by the current robot.counts.
static bool testRevs(int w) {
  const int32_t target = (int32_t)(10 * robot.counts);
  Serial.printf("# REVS: mark wheel %s and the frame. Starting in 3 s...\n", WHEEL_NAME[w]);
  if (!waitMs(3000)) return false;
  int32_t c0[4], c[4];
  readCounts(c0);
  setWheel(w, 60);
  uint32_t t0 = millis();
  do {
    if (aborted()) return false;
    readCounts(c);
    if (millis() - t0 > 30000) {
      stopAll();
      Serial.println("# REVS: timeout (wheel not turning?)");
      return false;
    }
  } while (c[w] - c0[w] < target);
  stopAll();
  delay(500);
  readCounts(c);
  long total = c[w] - c0[w];
  Serial.printf("revs,%s,target=%ld,final=%ld\n", WHEEL_NAME[w], (long)target, total);
  Serial.println("# Look at the mark: if the wheel turned 10 + x revolutions (x = e.g. +0.05 past");
  Serial.println("# the start, -0.05 short of it), true counts/rev = final / (10 + x).");
  return true;
}

static void printHelp() {
  Serial.println();
  Serial.println("# Smorphi motor calibration. LIFT THE WHEELS OFF THE GROUND.");
  Serial.printf("# counts per rev: %.1f\n", robot.counts);
  Serial.println("# e=encoders d=direction b=deadband c=curve r1..r4=10-rev test a=d+b+c s=stop help=robot settings");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  settingsLoad();
  Wire.begin(I2C_SDA, I2C_SCL);
  if (!shield.begin()) {
    Serial.println("# ERROR: motor shield (PCA9685 @ 0x60) not found");
    while (true) delay(1000);
  }
  for (int w = 0; w < 4; w++) motor[w] = shield.getMotor(MOTOR_PORT[w]);
  stopAll();
  encodersBegin();
  printHelp();
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  if (settingsCommand(cmd.c_str())) return;

  bool ok = true;
  char c = cmd[0];
  if (c == 'e') testEncoders();
  else if (c == 'd') ok = testDirection();
  else if (c == 'b') ok = testDeadband();
  else if (c == 'c') ok = testCurve();
  else if (c == 'r' && cmd.length() >= 2 && cmd[1] >= '1' && cmd[1] <= '4') ok = testRevs(cmd[1] - '1');
  else if (c == 'a') ok = testDirection() && testDeadband() && testCurve();
  else if (c == 's') stopAll();
  else printHelp();

  stopAll();
  Serial.println(ok ? "# DONE" : "# STOPPED");
}
