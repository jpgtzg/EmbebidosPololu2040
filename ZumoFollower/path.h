#pragma once

#include "waypoints.h"
#include <stdbool.h>
#include <stdint.h>

#define STRAIGHT_SPEED 3500
#define CURVE_SPEED 2100
#define KAPPA_REF 0.04f
#define BRAKE_DIST_CM 35.0f
#define START_SPEED 800
#define ACCEL_STEP 250
#define TURN_SLOW_START_DEG 45.0f
#define TURN_SLOW_DEG 90.0f
#define KH_HEAD 32.0f
#define KP_CT 100.0f
#define KP_NL 0.0f
#define PID_P_MAX 1800.0f
#define KI_CT 60.0f
#define KD_CT 10.0f
#define PID_I_TERM_MAX 500.0f
#define PID_I_ACTIVE_CM 6.0f
#define PID_I_STRAIGHT_DEG 3.0f
#define PID_I_DECAY_S 0.5f
#define POSE_LATENCY_MS 80.0f
#define CM_S_PER_UNIT 0.008f
#define TRACK_CM 9.5f
#define TRAJ_STEP_CM 2.0f
#define LOOKAHEAD_PTS 4
#define FINAL_REGION_PTS 12
#define FINISH_RADIUS_CM 6.0f
#define LINE_FINISH_CM 2.5f
#define WP_REACH_CM 8.0f
#define PATH_MAX_POINTS 512
#define ARC_STEP_DEG 10.0f
#define C90_RADIUS_CM 10.0f

typedef struct {
  float x, y;
} pt_t;

typedef struct {
  pt_t p[PATH_MAX_POINTS];
  float hdg[PATH_MAX_POINTS];
  float kappa[PATH_MAX_POINTS];
  int n;
  int idx;
  float finish_cm;
  float v_cmd;
  float v_max;
  bool done;

  float pid_i;
  float last_k;

  int wp_seq[WP_COUNT];
  int wp_n;
  int wp_next;
  int wp_vertex[WP_COUNT];
  int8_t wp_state[WP_COUNT];
  float wp_dist[WP_COUNT];
} path_t;

typedef struct {
  uint32_t wp_new_reached;
  uint32_t wp_new_missed;
  int32_t left, right;
  float err_deg;
  float speed;
  float dist_end_cm;
  float xtrack_cm;
  float xtrack_signed_cm;
  float pid_p, pid_i, pid_d;
} drive_cmd_t;

extern bool turn_use_exit_heading;

void path_build(path_t *P);

void path_build_from(path_t *P, int from);

void path_build_line(path_t *P, float x0, float y0, float x1, float y1);

int path_nearest_wp(const pose_t *pose, float *dist_cm);

float path_start_heading_error(const path_t *P, const pose_t *pose);

void path_follow(path_t *P, const pose_t *pose, float dt_s, drive_cmd_t *out);

int path_wp_reached(const path_t *P);
int path_next_wp_id(const path_t *P);
