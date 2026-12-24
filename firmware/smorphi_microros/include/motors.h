// Adafruit Motor Shield V2 (PCA9685) motor output.
#pragma once

bool motorsBegin();
// pwm in -255..255; positive = robot-forward rotation of that wheel. Only writes I2C when the value changes.
void motorSet(int wheel, int pwm);
void motorsStop();
