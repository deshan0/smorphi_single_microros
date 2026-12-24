#include "motors.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MotorShield.h>

#include "config.h"

static const uint8_t ADDR = 0x60;
static const uint8_t REG_MODE1 = 0x00, REG_LED0 = 0x06, MODE1_SLEEP = 0x10;
static const int REFRESH_CYCLES = 100 / CONTROL_PERIOD_MS;
static const int UNKNOWN = 9999;  // forces a write

static Adafruit_MotorShield shield(ADDR);
static int last_pwm[4] = {UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN};
static int cycles = 0;

// PCA9685 channels of motor ports M1..M4 on the shield.
struct Port { uint8_t pwm, in1, in2; };
static const Port PORT[4] = {{8, 10, 9}, {13, 11, 12}, {2, 4, 3}, {7, 5, 6}};

// Written directly instead of through the Adafruit classes, because those ignore I2C errors.
static bool writeChannel(uint8_t ch, uint16_t on, uint16_t off) {
  Wire.beginTransmission(ADDR);
  Wire.write(REG_LED0 + 4 * ch);
  Wire.write(on & 0xFF);
  Wire.write(on >> 8);
  Wire.write(off & 0xFF);
  Wire.write(off >> 8);
  return Wire.endTransmission() == 0;
}
static bool writePin(uint8_t ch, bool high) { return writeChannel(ch, high ? 4096 : 0, 0); }

static bool writeMotor(int port, int pwm) {
  const Port &p = PORT[port - 1];
  bool ok = writeChannel(p.pwm, 0, abs(pwm) * 16);
  // Low side first, so both inputs are never high together.
  if (pwm > 0) return writePin(p.in2, false) & writePin(p.in1, true) & ok;
  if (pwm < 0) return writePin(p.in1, false) & writePin(p.in2, true) & ok;
  return writePin(p.in1, false) & writePin(p.in2, false) & ok;
}

// After a power dip the chip restarts asleep, with its outputs off, and needs setting up again.
enum ChipState { NO_ANSWER, ASLEEP, AWAKE };
static ChipState chipState() {
  Wire.beginTransmission(ADDR);
  Wire.write(REG_MODE1);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(ADDR, (uint8_t)1) != 1) return NO_ANSWER;
  return (Wire.read() & MODE1_SLEEP) ? ASLEEP : AWAKE;
}

bool motorsBegin() {
  Wire.begin(I2C_SDA, I2C_SCL);
  if (!shield.begin()) return false;  // also switches all outputs off
  Wire.setClock(400000);              // fewer ms per control cycle spent on I2C
  Wire.setTimeOut(10);
  for (int w = 0; w < 4; w++) last_pwm[w] = UNKNOWN;
  return true;
}

void motorsRewrite() {
  for (int w = 0; w < 4; w++) last_pwm[w] = UNKNOWN;
}

bool motorsWrite(const int pwm[4]) {
  bool refresh = ++cycles >= REFRESH_CYCLES;
  if (refresh) {
    cycles = 0;
    if (chipState() == ASLEEP && !motorsBegin()) return false;
  }
  bool ok = true;
  for (int w = 0; w < 4; w++) {
    int u = constrain(pwm[w], -255, 255);
    if (u == last_pwm[w] && !refresh) continue;
    bool sent = writeMotor(MOTOR_PORT[w], u);
    last_pwm[w] = sent ? u : UNKNOWN;
    ok &= sent;
  }
  return ok;
}
