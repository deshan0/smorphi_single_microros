#include "motors.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MotorShield.h>

#include "config.h"

static Adafruit_MotorShield shield(0x60);
static Adafruit_DCMotor *motor[4];
static int last_pwm[4] = {9999, 9999, 9999, 9999};  // force first write

bool motorsBegin() {
  Wire.begin(I2C_SDA, I2C_SCL);
  if (!shield.begin()) return false;
  Wire.setClock(400000);  // fewer ms per control cycle spent on I2C
  for (int w = 0; w < 4; w++) motor[w] = shield.getMotor(MOTOR_PORT[w]);
  motorsStop();
  return true;
}

void motorSet(int w, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm == last_pwm[w]) return;
  int old = last_pwm[w];
  last_pwm[w] = pwm;
  motor[w]->setSpeed(abs(pwm));
  // Direction pins only need writing when the direction changes.
  int new_dir = (pwm > 0) - (pwm < 0);
  int old_dir = (old > 0) - (old < 0);
  if (new_dir != old_dir || old == 9999)
    motor[w]->run(new_dir > 0 ? FORWARD : (new_dir < 0 ? BACKWARD : RELEASE));
}

void motorsStop() {
  for (int w = 0; w < 4; w++) motorSet(w, 0);
}
