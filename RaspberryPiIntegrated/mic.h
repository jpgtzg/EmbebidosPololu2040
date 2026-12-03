#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

#define MIC_FS 8000
#define MIC_BLOCK 240 // 30 ms window, bin = MIC_FS / MIC_BLOCK = 33.3 Hz

// Starts the ADC + double-buffer DMA acquisition. Must be called from the task
// that will process the blocks: its core receives the DMA interrupt, and that
// task is notified every time a block is ready.
void mic_init(TaskHandle_t task);

// Copies the ready block into out. Returns false if no block is waiting.
bool mic_take_block(uint16_t out[MIC_BLOCK]);
