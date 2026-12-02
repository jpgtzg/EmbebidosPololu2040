#pragma once

#include "mcp2515.h"
#include <stdbool.h>
#include <stdint.h>

// CAN frame IDs (standard 11-bit, 500 kbps), shared with the Zumo:
//   CAN_ID_POSE: [0]=seq [1]=flags [2..3]=x mm [4..5]=y mm [6..7]=angle 0.1 deg
//   CAN_ID_TIME: [0]=seq [1..4]=epoch ms (low 32 bits) [5..7]=unused
//   CAN_ID_TONE: [0]=seq [1]=tone (1 = A, 2 = B)
#define CAN_ID_POSE 0x300
#define CAN_ID_TIME 0x301
#define CAN_ID_TONE 0x302
//   CAN_ID_CMD: web page commands, see zumo_cmd.h
#define CAN_ID_CMD 0x310

// Result of the sends so far. "ok" means another node acknowledged the frame.
typedef struct {
  uint32_t sent, failed;
  bool last_ok;         // result of the latest send
  uint32_t last_ack_ms; // time since boot of the latest acknowledged frame
} can_stats_t;

// MCP2515 bring-up (init, bit rate, loopback self-test, NORMAL mode) and the
// mutex that serialises sends from both cores. Call once before the scheduler
// starts.
void can_bus_init(void);

// Sends one frame; safe to call from any task.
bool can_bus_send(const can_frame_t *frame);

// Copy of the send statistics; safe to call from any task.
can_stats_t can_bus_stats(void);
