// Receives the commands from the web page (via the Pico) over CAN.

#include "command.h"
#include "pico/stdlib.h"
#include <stdio.h>

// The Pico sends every command several times with the same seq, because a frame
// can be dropped here (single receive buffer) even though it was acknowledged.
#define REPEAT_WINDOW_MS 500

static command_t pending;
static bool has_pending = false;

static float get_mm_as_m(const uint8_t *p) {
  return (float)(uint16_t)(p[0] | (p[1] << 8)) / 1000.0f;
}

static bool is_repeat(uint8_t seq) {
  static int last_seq = -1;
  static absolute_time_t last_rx;
  bool repeat =
      seq == last_seq && absolute_time_diff_us(last_rx, get_absolute_time()) <
                             REPEAT_WINDOW_MS * 1000;
  last_seq = seq;
  last_rx = get_absolute_time();
  return repeat;
}

void command_handle_frame(const can_frame_t *f) {
  if (f->id != CAN_ID_CMD || f->dlc < 6)
    return;
  uint8_t id = f->data[1];
  if (id == CMD_HEARTBEAT || id > CMD_SET_MODE || is_repeat(f->data[0]))
    return;
  if (id == CMD_SET_MODE && f->data[2] >= MODE_COUNT)
    return;

  pending = (command_t){.id = (command_id_t)id,
                        .mode = (follower_mode_t)f->data[2],
                        .mute = f->data[2] != 0,
                        .r_m = get_mm_as_m(&f->data[2]),
                        .r0_m = get_mm_as_m(&f->data[4])};
  has_pending = true;
  printf("[CMD] seq=%u cmd=%u\n", f->data[0], id);
}

bool command_take(command_t *out) {
  if (!has_pending)
    return false;
  *out = pending;
  has_pending = false;
  return true;
}
