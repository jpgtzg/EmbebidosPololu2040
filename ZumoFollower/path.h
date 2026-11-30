#pragma once

#include "waypoints.h"
#include <stdbool.h>
#include <stdint.h>

#define STRAIGHT_SPEED 3000
#define CURVE_SPEED 1700
#define KAPPA_REF 0.08f
#define BRAKE_DIST_CM 25.0f
#define ACCEL_STEP 250
#define LOOKAHEAD_CM 10.0f
#define KP_TURN 20.0f
#define TURN_SLOW_DEG 50.0f
#define TRACK_CM 9.5f
#define FF_GAIN 0.5f
#define FINISH_RADIUS_CM 6.0f
#define LINE_FINISH_CM 2.5f
#define WP_REACH_CM 8.0f
#define PATH_MAX_POINTS 128
#define ARC_STEP_DEG 20.0f

typedef struct {
  float x, y;
} pt_t;

typedef struct {
  pt_t p[PATH_MAX_POINTS];
  float seg_kappa[PATH_MAX_POINTS];
  int n;
  int seg;
  float finish_cm;
  float v_cmd;
  bool done;

  int wp_seq[WP_COUNT];
  int wp_n;
  int wp_next;
  int wp_vertex[WP_COUNT];
  int8_t wp_state[WP_COUNT];
  float wp_dist[WP_COUNT];
} path_t;

typedef struct {
  uint16_t wp_new_reached;
  uint16_t wp_new_missed;
  int32_t left, right;
  float err_deg;
  float speed;
  float dist_end_cm;
  float xtrack_cm;
} drive_cmd_t;

void path_build(path_t *P);

void path_build_from(path_t *P, int from);

void path_build_line(path_t *P, float x0, float y0, float x1, float y1);

int path_nearest_wp(const pose_t *pose, float *dist_cm);

float path_start_heading_error(const path_t *P, const pose_t *pose);

void path_follow(path_t *P, const pose_t *pose, drive_cmd_t *out);

int path_wp_reached(const path_t *P);
int path_next_wp_id(const path_t *P);
