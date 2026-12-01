#ifndef MODES_H
#define MODES_H

#include "path.h" // pose_t
#include <stdbool.h>

typedef enum {
  MODE_IDLE,
  MODE_DRIVE_50CM,
  MODE_WAYPOINTS,
  MODE_GRAY_CIRCLE, // commanded from the web UI, no camera needed
} follower_mode_t;

const char *modes_name(follower_mode_t m);
void modes_reset(void);
void modes_rearm_check(const pose_t *pose);
void modes_step(follower_mode_t m, bool fresh, const pose_t *pose);
void modes_print_status(follower_mode_t m);

#endif // MODES_H
