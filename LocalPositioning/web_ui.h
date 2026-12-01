// Minimal HTTP server (lwIP raw TCP, port 80) with the gray-circle web UI.
//
//   GET /                      -> HTML page
//   GET /cmd?c=1&r=<mm>&r0=<mm> -> start (target radius, start radius)
//   GET /cmd?c=2               -> stop
//   GET /cmd?c=3&r0=<mm>       -> calibration sweep
//   GET /cmd?c=4               -> mute / unmute buzzer
//   GET /status                -> JSON with the last Zumo status frame
//
// Commands go to the Zumo as CAN frame 0x310; the Zumo answers with 0x311.

#ifndef WEB_UI_H
#define WEB_UI_H

#include "mcp2515.h"
#include <stdbool.h>

#define CAN_ID_GRAY_CMD 0x310
#define CAN_ID_GRAY_STATUS 0x311

bool web_ui_init(void);
// Feed every received CAN frame; returns true if it was a gray status frame.
bool web_ui_handle_frame(const can_frame_t *f);

#endif // WEB_UI_H
