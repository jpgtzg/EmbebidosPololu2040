#pragma once

#include "mcp2515.h"
#include <stdbool.h>
#include <stdint.h>

#define CAN_ID_POSE 0x300
#define CAN_ID_TIME 0x301
#define CAN_ID_TONE 0x302
#define CAN_ID_CMD 0x310

typedef struct {
  uint32_t sent, failed;
  bool last_ok;
  uint32_t last_ack_ms;
} can_stats_t;

void can_bus_init(void);

bool can_bus_send(const can_frame_t *frame);

can_stats_t can_bus_stats(void);
