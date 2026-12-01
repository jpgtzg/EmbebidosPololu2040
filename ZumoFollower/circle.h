// Gray-circle mode: seek a target radius and trace the arc of constant gray.

#ifndef CIRCLE_H
#define CIRCLE_H

#include "mcp2515.h"
#include <stdbool.h>
#include <stdint.h>

// Command: [0]=seq [1]=cmd [2..3]=target radius mm [4..5]=start radius mm (LE)
#define CAN_ID_GRAY_CMD 0x310
// Status: [0]=seq [1]=state [2]=band [3]=flags [4..5]=radius mm [6..7]=swept 0.1 deg
#define CAN_ID_GRAY_STATUS 0x311

enum {
  GRAY_CMD_START = 1,
  GRAY_CMD_STOP = 2,
  GRAY_CMD_CALIBRATE = 3,
  GRAY_CMD_MUTE = 4, // toggle
};

typedef enum {
  CS_IDLE,
  CS_SEEK,     // straight along the diagonal to the target radius
  CS_TURN,     // 90 deg left in place
  CS_ARC_OUT,  // CCW arc to the far edge
  CS_PIVOT,    // unused, kept so the status codes stay stable
  CS_ARC_BACK, // same arc in reverse to the near edge
  CS_DONE,
  CS_ABORT,
  CS_CALIBRATE,
} circle_state_t;

#define GRAY_FLAG_MUTED 0x01
#define GRAY_FLAG_GRAY_VALID 0x02

void circle_init(void);
bool circle_handle_frame(const can_frame_t *f); // true if it was a gray command
void circle_step(void);
void circle_stop(const char *why);
const char *circle_state_name(void);

#endif // CIRCLE_H
