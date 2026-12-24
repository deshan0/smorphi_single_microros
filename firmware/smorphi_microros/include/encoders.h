// Quadrature encoders, 4x decoding (both edges of A and B), interrupt driven.
#pragma once
#include <stdint.h>

void encodersBegin();
// Sign-corrected cumulative counts (robot-forward rotation is positive). Wheel order W1 FL, W2 FR, W3 RR, W4 RL.
void encodersRead(int32_t out[4]);
