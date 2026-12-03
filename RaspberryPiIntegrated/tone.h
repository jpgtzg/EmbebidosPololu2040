#pragma once

#include <stdint.h>

// What the detector is doing right now. Written by tone_task (core 1) and read
// by the web page (core 0); every field is a single word, so no lock is needed.
typedef struct {
  volatile int detected;      // 0 none, 1 A, 2 B
  volatile int last_tone;     // last tone sent to the Zumo (0 = none yet)
  volatile uint32_t last_tone_ms;
  volatile int calibrating;   // 1 while measuring the silence floor
  volatile int snr_a_db, snr_b_db;
  volatile int rms, p2p;      // microphone level in ADC counts
  volatile uint32_t blocks;   // windows processed (proves the mic is running)
  volatile int stack_free;    // words never used of the tone task stack
  volatile uint32_t sent, failed; // CAN tone frames
} tone_status_t;

extern tone_status_t tone_status;

// FreeRTOS task (core 1): listens to the microphone, detects tone A (1000 Hz)
// or tone B (1500 Hz) and sends it to the Zumo over CAN.
void tone_task(void *pvParameters);
