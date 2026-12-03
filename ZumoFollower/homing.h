// Drives the robot from anywhere on the board to a start pose, using the camera.
// Steers toward it while moving, forward or backward (the board has no
// obstacles), then turns in place to the final heading.

#ifndef HOMING_H
#define HOMING_H

#include "path.h" // pose_t
#include <stdbool.h>

typedef enum { HOMING_BUSY, HOMING_ARRIVED, HOMING_FAILED } homing_result_t;

void homing_begin(const pose_t *target);

// Call every loop until it stops returning HOMING_BUSY. It owns the motors, and
// arrives at once, without moving, if the robot is already on the target.
homing_result_t homing_step(bool fresh, const pose_t *pose);

// What it is doing, for the serial status line.
const char *homing_status(void);

#endif // HOMING_H
