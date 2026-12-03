#ifndef TONE_H
#define TONE_H

#include "mcp2515.h"

// CAN_ID_TONE: [0]=seq [1]=tone (1 = A, 2 = B), sent by the RaspberryPiIntegrated
// Pico when its microphone detects a tone.
#define CAN_ID_TONE 0x302

// Latch the tone from a CAN frame; ignores other IDs.
void tone_handle_frame(const can_frame_t *f);

// Latest tone not yet consumed: 0 none, 1 A, 2 B.
int tone_peek(void);

// Forget the latched tone.
void tone_clear(void);

#endif // TONE_H
