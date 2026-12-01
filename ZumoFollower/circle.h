// Gray-circle mode: drive out to a target radius of the gray terrain and trace
// the arc of constant gray (centered on the white corner), using only the
// reflectance sensors and the wheel encoders. The buzzer plays one note per
// gray band.
//
// Start position (operator): S3 over the diagonal of the terrain, start_r
// metres from the white corner, robot facing away from the corner.
//
//   SEEK      straight along the diagonal until S3 is at the target radius
//   TURN      90 deg left in place: now tangent, counter-clockwise
//   ARC_OUT   CCW arc from 45 deg to the far edge (90 deg - margin)
//   PIVOT     180 deg in place
//   ARC_BACK  CW arc all the way to the near edge (0 deg + margin)
//   DONE
// The terrain is only the quarter disk around the corner, so ARC_OUT +
// ARC_BACK draw the whole quarter circle that fits inside it.

#ifndef CIRCLE_H
#define CIRCLE_H

#include "mcp2515.h"
#include <stdbool.h>
#include <stdint.h>

// CAN command from the gateway (web UI) to the Zumo.
//   [0]=seq [1]=cmd [2..3]=target radius mm (u16 LE) [4..5]=start radius mm
#define CAN_ID_GRAY_CMD 0x310
// CAN status from the Zumo to the gateway, every STATUS_PERIOD_MS.
//   [0]=seq [1]=state [2]=band [3]=flags [4..5]=gray radius mm (u16 LE)
//   [6..7]=arc swept so far, 0.1 deg (i16 LE)
#define CAN_ID_GRAY_STATUS 0x311

enum {
  GRAY_CMD_START = 1,
  GRAY_CMD_STOP = 2,
  GRAY_CMD_CALIBRATE = 3,
  GRAY_CMD_MUTE = 4, // toggle
};

typedef enum {
  CS_IDLE,
  CS_SEEK,
  CS_TURN,
  CS_ARC_OUT,
  CS_PIVOT,
  CS_ARC_BACK,
  CS_DONE,
  CS_ABORT,
  CS_CALIBRATE,
} circle_state_t;

#define GRAY_FLAG_MUTED 0x01
#define GRAY_FLAG_GRAY_VALID 0x02

void circle_init(void);
// Returns true if the frame was a gray command (caller should switch mode).
bool circle_handle_frame(const can_frame_t *f);
// One control step; call every loop while the gray mode is active.
void circle_step(void);
// Stop motors and buzzer (mode change or emergency stop).
void circle_stop(const char *why);
const char *circle_state_name(void);

#endif // CIRCLE_H
