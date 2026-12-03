#pragma once

#include <stdbool.h>
#include <stdint.h>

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

bool zumo_cmd_send(int cmd, int value, int r0_mm);

int zumo_cmd_last_mode(void);

void zumo_cmd_heartbeat(void);
