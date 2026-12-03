#pragma once

#include <stdint.h>

typedef struct {
  volatile int detected;
  volatile int last_tone;
  volatile uint32_t last_tone_ms;
  volatile int calibrating;
  volatile int snr_a_db, snr_b_db;
  volatile int rms, p2p;
  volatile uint32_t blocks;
  volatile int stack_free;
  volatile uint32_t sent, failed;
} tone_status_t;

extern tone_status_t tone_status;

void tone_task(void *pvParameters);
