#include "encoders.h"

#include <Arduino.h>
#include "soc/gpio_reg.h"

#include "config.h"

static volatile int32_t enc_raw[4];
static volatile uint8_t enc_state[4];
static portMUX_TYPE enc_mux = portMUX_INITIALIZER_UNLOCKED;

// index = (previous AB << 2) | current AB
static const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static inline uint8_t IRAM_ATTR readAB(int w) {
  uint32_t in = REG_READ(GPIO_IN_REG);  // all encoder pins are < 32
  return (((in >> ENC_A[w]) & 1) << 1) | ((in >> ENC_B[w]) & 1);
}

template <int W>
static void IRAM_ATTR encIsr() {
  portENTER_CRITICAL_ISR(&enc_mux);
  uint8_t s = readAB(W);
  enc_raw[W] += QDEC[(enc_state[W] << 2) | s];
  enc_state[W] = s;
  portEXIT_CRITICAL_ISR(&enc_mux);
}

void encodersBegin() {
  void (*isr[4])() = {encIsr<0>, encIsr<1>, encIsr<2>, encIsr<3>};
  for (int w = 0; w < 4; w++) {
    pinMode(ENC_A[w], INPUT_PULLUP);
    pinMode(ENC_B[w], INPUT_PULLUP);
    enc_state[w] = readAB(w);
    attachInterrupt(digitalPinToInterrupt(ENC_A[w]), isr[w], CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_B[w]), isr[w], CHANGE);
  }
}

void encodersRead(int32_t out[4]) {
  portENTER_CRITICAL(&enc_mux);
  for (int w = 0; w < 4; w++) out[w] = enc_raw[w] * ENC_SIGN[w];
  portEXIT_CRITICAL(&enc_mux);
}
