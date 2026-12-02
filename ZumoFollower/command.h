#ifndef COMMAND_H
#define COMMAND_H

#include "mcp2515.h"
#include "modes.h"
#include <stdbool.h>

// CAN_ID_CMD: [0]=seq [1]=cmd [2..3]=target mm [4..5]=start mm (LE), sent by the
// RaspberryPiIntegrated web page. CMD_MUTE and CMD_SET_MODE use [2] as value.
// The Zumo never answers.
#define CAN_ID_CMD 0x310

typedef enum {
  CMD_HEARTBEAT = 0, // lets the Pico check the bus; ignored here
  CMD_GRAY_START = 1,
  CMD_GRAY_STOP = 2,
  CMD_GRAY_CALIBRATE = 3,
  CMD_MUTE = 4,     // [2]: 1 = mute, 0 = sound
  CMD_SET_MODE = 5, // [2]: follower_mode_t
} command_id_t;

typedef struct {
  command_id_t id;
  follower_mode_t mode; // CMD_SET_MODE
  bool mute;            // CMD_MUTE
  float r_m, r0_m;      // CMD_GRAY_START / CMD_GRAY_CALIBRATE
} command_t;

// Latch the command from a CAN frame; ignores other IDs and repeated sends.
void command_handle_frame(const can_frame_t *f);

// Copies the pending command to out and consumes it; false if there is none.
bool command_take(command_t *out);

#endif // COMMAND_H
