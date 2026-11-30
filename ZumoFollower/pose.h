#ifndef POSE_H
#define POSE_H

#include "mcp2515.h"
#include "path.h" // pose_t
#include <stdbool.h>
#include <stdint.h>

// Latest decoded pose of the robot, as received from LocalPositioning over CAN.
typedef struct {
  bool valid;             // at least one complete pose/time pair received
  bool board_detected;
  bool marker_found;      // false => x/y/angle are not meaningful
  float x_m;
  float y_m;
  float angle_deg;
  uint32_t timestamp_ms;  // epoch ms, low 32 bits
  uint8_t seq;
} robot_state_t;

// Halves of a pose/time pair, matched by sequence number.
typedef struct {
  bool have_pose;
  uint8_t pose_seq;
  uint8_t flags;
  int16_t x, y, angle;
  bool have_time;
  uint8_t time_seq;
  uint32_t time_ms;
} pending_pair_t;

// Decode one CAN frame (pose or time); ignores other IDs.
void pose_handle_frame(const can_frame_t *f);

// Marks the pose invalid (and warns once) if none arrived for POSE_STALE_MS.
void pose_check_stale(void);

// Restart the stale timer (call once after the bus is up).
void pose_reset_timer(void);

bool pose_usable(void); // valid pose with the robot marker found
bool pose_is_fresh(void); // true once per new pose (by seq)
pose_t current_pose(void); // latest pose in cm / degrees

#endif // POSE_H
