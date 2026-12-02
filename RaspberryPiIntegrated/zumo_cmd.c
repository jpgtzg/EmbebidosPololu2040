// Encodes the web page commands and sends them to the Zumo over CAN.

#include "zumo_cmd.h"
#include "FreeRTOS.h"
#include "can_bus.h"
#include "task.h"
#include <stdio.h>

// A command is repeated with the same seq: the Zumo has a single receive buffer
// and can drop a frame even though it was acknowledged. It ignores the repeats.
#define REPEATS 3
#define REPEAT_GAP_MS 10
#define MAX_MM 2000

static uint8_t seq = 0;
static int last_mode = -1;

static can_frame_t make_frame(zumo_cmd_t cmd, uint16_t value, uint16_t r0_mm) {
  can_frame_t f = {.id = CAN_ID_CMD, .dlc = 6};
  f.data[0] = seq;
  f.data[1] = (uint8_t)cmd;
  f.data[2] = (uint8_t)(value & 0xFF);
  f.data[3] = (uint8_t)(value >> 8);
  f.data[4] = (uint8_t)(r0_mm & 0xFF);
  f.data[5] = (uint8_t)(r0_mm >> 8);
  return f;
}

bool zumo_cmd_send(int cmd, int value, int r0_mm) {
  if (cmd < ZUMO_CMD_GRAY_START || cmd > ZUMO_CMD_SET_MODE || value < 0 ||
      value > MAX_MM || r0_mm < 0 || r0_mm > MAX_MM)
    return false;
  if (cmd == ZUMO_CMD_SET_MODE && value >= ZUMO_MODE_COUNT)
    return false;

  seq++;
  can_frame_t f = make_frame((zumo_cmd_t)cmd, (uint16_t)value, (uint16_t)r0_mm);
  bool ok = false;
  for (int i = 0; i < REPEATS; i++) {
    if (i > 0)
      vTaskDelay(pdMS_TO_TICKS(REPEAT_GAP_MS));
    if (can_bus_send(&f))
      ok = true;
    else if (!ok)
      break; // nothing on the bus: do not block on more timeouts
  }
  printf("[UI] cmd=%d value=%d r0=%d -> CAN %s\n", cmd, value, r0_mm,
         ok ? "ok" : "FAILED");

  // start and calibrate switch the Zumo to gray-circle mode by themselves
  if (ok && cmd == ZUMO_CMD_SET_MODE)
    last_mode = value;
  else if (ok &&
           (cmd == ZUMO_CMD_GRAY_START || cmd == ZUMO_CMD_GRAY_CALIBRATE))
    last_mode = ZUMO_MODE_GRAY_CIRCLE;
  return ok;
}

int zumo_cmd_last_mode(void) { return last_mode; }

void zumo_cmd_heartbeat(void) {
  can_frame_t f = make_frame(ZUMO_CMD_HEARTBEAT, 0, 0);
  can_bus_send(&f);
}
