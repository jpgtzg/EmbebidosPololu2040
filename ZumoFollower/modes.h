#ifndef MODES_H
#define MODES_H

#include "path.h" // pose_t
#include <stdbool.h>

// The values are sent over CAN by the Pico (see command.h): keep them in sync
// with RaspberryPiIntegrated/zumo_cmd.h.
typedef enum {
  MODE_IDLE = 0,
  MODE_WAYPOINTS = 1,
  MODE_WAYPOINT_MICROPHONE = 2,
  MODE_GRAY_CIRCLE = 3,
  MODE_COUNT,
} follower_mode_t;

const char *modes_name(follower_mode_t m);
void modes_reset(void);
void modes_rearm_check(const pose_t *pose);
void modes_step(follower_mode_t m, bool fresh, const pose_t *pose);
void modes_print_status(follower_mode_t m);

// Gray-circle commands; call them with the mode already set to MODE_GRAY_CIRCLE.
// Start and calibrate drive to GRAY_START first if the robot is not there.
void modes_gray_start(float r_m, float r0_m);
void modes_gray_calibrate(float r0_m);
void modes_gray_stop(void);

#endif // MODES_H
