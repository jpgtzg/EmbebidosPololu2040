#include "modes.h"
#include "motors.h"
#include "path.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "pose.h"
#include "tone.h"
#include <math.h>
#include <stdio.h>

#define A_DISTANCE_CM 50.0f
#define START_MAX_DIST_CM 15.0f
#define START_MAX_HEAD_DEG 60.0f
#define MAX_XTRACK_CM 25.0f
// after DONE/ABORT, re-arm if the robot is moved more than this or the pose is
// lost
#define REARM_MOVE_CM 20.0f

// Microphone mode: a tone makes the robot stop and turn around in place
#define TURN_SPEED 1200
#define TURN_DONE_DEG 45.0f
#define TURN_TIMEOUT_MS 6000

// ---- Path-following machinery shared by the path-based modes ---------------
typedef enum { RUN_IDLE, RUN_RUNNING, RUN_DONE, RUN_ABORT } run_state_t;

static path_t path;
static drive_cmd_t cmd;
static run_state_t run_st = RUN_IDLE;
static pose_t start_pose;
static pose_t stop_pose;
static absolute_time_t run_start;
static absolute_time_t last_follow;
static absolute_time_t next_log;
static bool have_last_follow = false;
static const char *idle_why = "waiting for pose";

typedef enum { MIC_WAIT, MIC_TURN, MIC_RUN } mic_phase_t;
static mic_phase_t mic_phase = MIC_WAIT;
static bool mic_reverse = false;
static absolute_time_t turn_start;

static float run_time_s(void) {
  return absolute_time_diff_us(run_start, get_absolute_time()) / 1e6f;
}

static void start_run(const pose_t *pose) {
  start_pose = *pose;
  run_start = get_absolute_time();
  have_last_follow = false;
  next_log = get_absolute_time();
  run_st = RUN_RUNNING;
  yellow_led(true);
  printf("[START] pose=(%.1f, %.1f, %.1f) points=%d\n", (double)pose->x_cm,
         (double)pose->y_cm, (double)pose->theta_deg, path.n);
}

static void stop_run(run_state_t final_state) {
  motors_set_speeds(0, 0);
  run_st = final_state;
  stop_pose = current_pose();
  yellow_led(false);
}

// One control step while RUNNING. Call every loop; it only computes a new
// command when a fresh pose arrived, and stops the motors if the pose is lost.
static void follow_step(bool fresh, const pose_t *pose) {
  if (!pose_usable()) {
    motors_set_speeds(0, 0);
    return;
  }
  if (!fresh)
    return;

  absolute_time_t now = get_absolute_time();
  float dt = have_last_follow
                 ? absolute_time_diff_us(last_follow, now) / 1e6f
                 : 0.05f;
  last_follow = now;
  have_last_follow = true;

  path_follow(&path, pose, dt, &cmd);

  if (time_reached(next_log)) {
    next_log = make_timeout_time_ms(250);
    printf("ct=%.1f eh=%.1f v=%d P=%.0f I=%.0f D=%.0f L=%d R=%d\n",
           (double)cmd.xtrack_signed_cm, (double)cmd.err_deg, (int)cmd.speed,
           (double)cmd.pid_p, (double)cmd.pid_i, (double)cmd.pid_d,
           (int)cmd.left, (int)cmd.right);
  }

  for (int k = 0; k < WP_COUNT; k++) {
    if (cmd.wp_new_reached & (1u << k))
      printf("[P%d] reached at %.1f s (%.1f cm)\n", WAYPOINTS[k].id,
             (double)run_time_s(), (double)path.wp_dist[k]);
    if (cmd.wp_new_missed & (1u << k))
      printf("[P%d] MISSED\n", WAYPOINTS[k].id);
  }

  if (path.done) {
    stop_run(RUN_DONE);
    printf("[DONE] %.1f s | final pose=(%.1f, %.1f, %.1f)\n",
           (double)run_time_s(), (double)pose->x_cm, (double)pose->y_cm,
           (double)pose->theta_deg);
  } else if (cmd.xtrack_cm > MAX_XTRACK_CM) {
    stop_run(RUN_ABORT);
    printf("[STOP] off the route (%.1f cm)\n", (double)cmd.xtrack_cm);
  } else {
    motors_set_speeds(cmd.left, cmd.right);
  }
}

// ---- Modes ---------------------------------------------------------------
static void mode_idle_step(void) { motors_set_speeds(0, 0); }

// Closed-loop straight line: A_DISTANCE_CM along +y from the pose at start.
static void mode_drive_50cm_step(bool fresh, const pose_t *pose) {
  if (run_st == RUN_IDLE) {
    if (!pose_usable()) {
      idle_why = "no camera pose";
      return;
    }
    path_build_line(&path, pose->x_cm, pose->y_cm, pose->x_cm,
                    pose->y_cm + A_DISTANCE_CM);
    float he = path_start_heading_error(&path, pose);
    if (fabsf(he) > START_MAX_HEAD_DEG)
      idle_why = "bad heading (must face +y)";
    else
      start_run(pose);
  }

  if (run_st == RUN_RUNNING) {
    follow_step(fresh, pose);
    if (fresh && run_st == RUN_RUNNING)
      printf("dif_cm=%.1f\n", (double)(pose->y_cm - start_pose.y_cm));
  }
}

static void mode_waypoints_step(bool fresh, const pose_t *pose) {
  if (run_st == RUN_IDLE) {
    if (!pose_usable()) {
      idle_why = "no camera pose";
      return;
    }
    float d;
    int k = path_nearest_wp(pose, &d);
    path_build_from(&path, k);
    float he = path_start_heading_error(&path, pose);
    if (d > START_MAX_DIST_CM)
      idle_why = "too far from a waypoint";
    else if (fabsf(he) > START_MAX_HEAD_DEG)
      idle_why = "bad heading";
    else
      start_run(pose);
  }

  if (run_st == RUN_RUNNING)
    follow_step(fresh, pose);
}

// Runs the lap from the robot's position. A tone changes the direction while it
// runs: tone A = forward, tone B = reverse. The robot stops, rotates in place
// and continues the same loop the other way from where it is.
static void build_lap(const pose_t *pose) {
  if (mic_reverse)
    path_build_reverse(&path);
  else
    path_build_from(&path, WP_FINAL_IDX);
  path_trim_to_pose(&path, pose);
}

static void mode_waypoint_microphone_step(bool fresh, const pose_t *pose) {
  // the run finished and the robot was re-armed: start a new forward lap
  if (mic_phase == MIC_RUN && run_st == RUN_IDLE)
    mic_phase = MIC_WAIT;

  if (mic_phase == MIC_WAIT) {
    motors_set_speeds(0, 0);
    tone_clear();
    if (!pose_usable()) {
      idle_why = "no camera pose";
      return;
    }
    mic_reverse = false;
    path_build_from(&path, WP_FINAL_IDX);
    float d = path_trim_to_pose(&path, pose);
    if (d > START_MAX_DIST_CM)
      idle_why = "too far from the route";
    else if (fabsf(path_start_heading_error(&path, pose)) > START_MAX_HEAD_DEG)
      idle_why = "bad heading";
    else {
      start_run(pose);
      mic_phase = MIC_RUN;
    }
    return;
  }

  if (mic_phase == MIC_RUN) {
    int tone = tone_peek();
    tone_clear();
    if (tone != 0 && run_st == RUN_RUNNING && pose_usable() &&
        (tone == 2) != mic_reverse) {
      motors_set_speeds(0, 0);
      mic_reverse = (tone == 2);
      build_lap(pose);
      turn_start = get_absolute_time();
      printf("[TURN] now going %s\n", mic_reverse ? "reverse" : "forward");
      mic_phase = MIC_TURN;
      return;
    }
    if (run_st == RUN_RUNNING)
      follow_step(fresh, pose);
    return;
  }

  // MIC_TURN: rotate in place until the new direction is ahead, then continue
  if (!pose_usable() || absolute_time_diff_us(turn_start, get_absolute_time()) >
                            TURN_TIMEOUT_MS * 1000) {
    stop_run(RUN_ABORT);
    printf("[TURN] gave up\n");
    mic_phase = MIC_RUN;
    return;
  }
  float he = path_start_heading_error(&path, pose);
  if (fabsf(he) < TURN_DONE_DEG) {
    motors_set_speeds(0, 0);
    have_last_follow = false;
    mic_phase = MIC_RUN;
  } else if (he > 0.0f) {
    motors_set_speeds(-TURN_SPEED, TURN_SPEED); // path is to the left
  } else {
    motors_set_speeds(TURN_SPEED, -TURN_SPEED);
  }
}

// ---- Public API ------------------------------------------------------------
const char *modes_name(follower_mode_t m) {
  switch (m) {
  case MODE_IDLE:
    return "IDLE";
  case MODE_DRIVE_50CM:
    return "DRIVE_50CM";
  case MODE_WAYPOINTS:
    return "WAYPOINTS";
  case MODE_WAYPOINT_MICROPHONE:
    return "WAYPOINT_MICROPHONE";
  }
  return "?";
}

void modes_reset(void) {
  mic_phase = MIC_WAIT;
  tone_clear();
  run_st = RUN_IDLE;
  idle_why = "waiting for pose";
  motors_set_speeds(0, 0);
  yellow_led(false);
}

void modes_rearm_check(const pose_t *pose) {
  if ((run_st == RUN_DONE || run_st == RUN_ABORT) &&
      (!pose_usable() || hypotf(pose->x_cm - stop_pose.x_cm,
                                pose->y_cm - stop_pose.y_cm) > REARM_MOVE_CM)) {
    run_st = RUN_IDLE;
    idle_why = "waiting for pose";
    printf("[READY] re-armed, waiting to start\n");
  }
}

void modes_step(follower_mode_t m, bool fresh, const pose_t *pose) {
  switch (m) {
  case MODE_IDLE:
    mode_idle_step();
    break;
  case MODE_DRIVE_50CM:
    mode_drive_50cm_step(fresh, pose);
    break;
  case MODE_WAYPOINTS:
    mode_waypoints_step(fresh, pose);
    break;
  case MODE_WAYPOINT_MICROPHONE:
    mode_waypoint_microphone_step(fresh, pose);
    break;
  }
}

void modes_print_status(follower_mode_t m) {
  if (m != MODE_IDLE && run_st != RUN_RUNNING) {
    static const char *names[] = {"IDLE", "RUN", "DONE", "ABORT"};
    printf("%s %s%s\n", names[run_st], run_st == RUN_IDLE ? "| " : "",
           run_st == RUN_IDLE ? idle_why : "");
  }
}
