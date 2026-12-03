#pragma once

#include <stdbool.h>
#include <stdint.h>

// Robot pose as last reported by the camera (centre of the field is 0, 0).
typedef struct {
  float x_m, y_m, angle_deg;
  uint32_t age_ms; // time since that packet arrived
} robot_pose_t;

// FreeRTOS task (core 0): receives the vision UDP packets over Wi-Fi, extracts
// the robot pose and forwards it to the Zumo over CAN.
void localisation_task(void *pvParameters);

// False if no packet arrived yet or the latest one did not see the robot. Call
// only from the lwIP context (same task), so it needs no lock.
bool localisation_robot_pose(robot_pose_t *out);
