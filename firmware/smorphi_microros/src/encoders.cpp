#include "encoders.h"

#include <Arduino.h>
#include "soc/gpio_reg.h"

#include "settings.h"

// The interrupt code and its data are in RAM, so it never waits for the flash cache.
struct Encoder {
  uint8_t a, b;
  volatile uint8_t state;
  volatile int32_t count;
};
static DRAM_ATTR Encoder enc[4];
static portMUX_TYPE enc_mux = portMUX_INITIALIZER_UNLOCKED;

// index = (previous AB << 2) | current AB
static const DRAM_ATTR int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static void IRAM_ATTR encIsr(void *arg) {
  Encoder *e = (Encoder *)arg;
  portENTER_CRITICAL_ISR(&enc_mux);
  uint32_t in = REG_READ(GPIO_IN_REG);  // all encoder pins are < 32
  uint8_t s = (((in >> e->a) & 1) << 1) | ((in >> e->b) & 1);
  e->count += QDEC[(e->state << 2) | s];
  e->state = s;
  portEXIT_CRITICAL_ISR(&enc_mux);
}

void encodersBegin() {
  for (int w = 0; w < 4; w++) {
    Encoder &e = enc[w];
    e.a = robot.enc_a[w];
    e.b = robot.enc_b[w];
    pinMode(e.a, INPUT_PULLUP);
    pinMode(e.b, INPUT_PULLUP);
    e.state = (digitalRead(e.a) << 1) | digitalRead(e.b);
    attachInterruptArg(digitalPinToInterrupt(e.a), encIsr, &e, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(e.b), encIsr, &e, CHANGE);
  }
}

void encodersRead(int32_t out[4]) {
  portENTER_CRITICAL(&enc_mux);
  for (int w = 0; w < 4; w++) out[w] = enc[w].count;
  portEXIT_CRITICAL(&enc_mux);
  for (int w = 0; w < 4; w++) out[w] *= robot.enc_sign[w];
}
