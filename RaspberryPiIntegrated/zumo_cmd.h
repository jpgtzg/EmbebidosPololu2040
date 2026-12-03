#pragma once

#include <stdbool.h>
#include <stdint.h>

// Commands to the Zumo on CAN_ID_CMD (one-way; must match ZumoFollower/command.h
// and modes.h):
//   [0]=seq [1]=cmd [2..3]=target mm [4..5]=start mm (LE)
//   ZUMO_CMD_MUTE and ZUMO_CMD_SET_MODE use [2] as their value.
typedef enum {
  ZUMO_CMD_HEARTBEAT = 0,
  ZUMO_CMD_GRAY_START = 1,
  ZUMO_CMD_GRAY_STOP = 2,
  ZUMO_CMD_GRAY_CALIBRATE = 3,
  ZUMO_CMD_MUTE = 4,
  ZUMO_CMD_SET_MODE = 5,
} zumo_cmd_t;

typedef enum {
  ZUMO_MODE_IDLE = 0,
  ZUMO_MODE_WAYPOINTS = 1,
  ZUMO_MODE_WAYPOINT_MICROPHONE = 2,
  ZUMO_MODE_GRAY_CIRCLE = 3,
  ZUMO_MODE_COUNT,
} zumo_mode_t;

// Sends one command. value is the target radius in mm (start), the mute flag or
// the mode; r0_mm is the start radius. False if the arguments are out of range
// or no node acknowledged the frame.
bool zumo_cmd_send(int cmd, int value, int r0_mm);

// Last mode requested from the Zumo, or -1 if none since boot. The Zumo does not
// report back, so this is not necessarily its current mode.
int zumo_cmd_last_mode(void);

// Sends a frame the Zumo ignores, so the bus state stays current when idle.
void zumo_cmd_heartbeat(void);
