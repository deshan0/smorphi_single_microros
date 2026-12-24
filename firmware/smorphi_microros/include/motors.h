// Adafruit Motor Shield V2 (PCA9685) motor output.
#pragma once

// Resets the motor chip (all outputs off). False if it does not answer.
bool motorsBegin();
// The next motorsWrite sends every output again, changed or not.
void motorsRewrite();
// Call once per control cycle. pwm in -255..255; positive = robot-forward rotation of that wheel.
// Writes on change, repeats every output about every 100 ms, and retries failed writes on the next cycle: the chip
// holds its last output, so a lost "stop" would otherwise keep a wheel turning. False if a write failed.
bool motorsWrite(const int pwm[4]);
