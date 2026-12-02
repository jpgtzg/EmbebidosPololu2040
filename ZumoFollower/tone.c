// Receives the tone command (A or B) detected by the Pico's microphone.

#include "tone.h"
#include <stdio.h>

static int pending_tone = 0;

void tone_handle_frame(const can_frame_t *f) {
  if (f->id != CAN_ID_TONE || f->dlc < 2)
    return;
  if (f->data[1] != 1 && f->data[1] != 2)
    return;

  pending_tone = f->data[1];
  printf("[TONE] %c\n", pending_tone == 1 ? 'A' : 'B');
}

int tone_peek(void) { return pending_tone; }

void tone_clear(void) { pending_tone = 0; }
