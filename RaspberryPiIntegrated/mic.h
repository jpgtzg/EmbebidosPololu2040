#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

#define MIC_FS 8000
#define MIC_BLOCK 240

void mic_init(TaskHandle_t task);

bool mic_take_block(uint16_t out[MIC_BLOCK]);
