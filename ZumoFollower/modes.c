#include "modes.h"
#include "circle.h"
#include "homing.h"
#include "motors.h"
#include "path.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "pose.h"
#include "tone.h"
#include <math.h>
#include <stdio.h>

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
#define LAP_PAUSE_MS 2000

// ---- Path-following machinery shared by the path-based modes ---------------
typedef enum { RUN_IDLE, RUN_RUNNING, RUN_DONE, RUN_ABORT } run_state_t;

static path_t path;
static drive_cmd_t cmd;
static run_state_t run_st = RUN_IDLE;
static pose_t stop_pose;
static absolute_time_t run_start;
static absolute_time_t last_follow;
static bool have_last_follow = false;
static const char *idle_why = "waiting for pose";

typedef enum { MIC_WAIT, MIC_RUN, MIC_TURN, MIC_PAUSE } mic_phase_t;
static mic_phase_t mic_phase = MIC_WAIT;
static bool mic_reverse = false;
static absolute_time_t turn_start;
static absolute_time_t pause_start;

static bool homing = false; // homing_begin was called and has not finished

// What the gray-circle mode does once the robot is on its start pose.
typedef enum { GRAY_WAIT, GRAY_START_RUN, GRAY_CALIBRATE } gray_request_t;
static gray_request_t gray_request = GRAY_WAIT;
static bool gray_parked = false; // no more homing: waiting or running
static float gray_r_m, gray_r0_m;

static float run_time_s(void) {
  return absolute_time_diff_us(run_start, get_absolute_time()) / 1e6f;
}

static void start_run(const pose_t *pose) {
  run_start = get_absolute_time();
  have_last_follow = false;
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
  float dt =
      have_last_follow ? absolute_time_diff_us(last_follow, now) / 1e6f : 0.05f;
  last_follow = now;
  have_last_follow = true;

  path_follow(&path, pose, dt, &cmd);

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

// Every driving mode first takes the robot to its start pose.
static homing_result_t go_to_start(const pose_t *start, bool fresh,
                                   const pose_t *pose) {
  if (!homing) {
    homing_begin(start);
    homing = true;
    yellow_led(true);
  }
  homing_result_t result = homing_step(fresh, pose);
  idle_why = homing_status();
  if (result != HOMING_BUSY) {
    homing = false;
    yellow_led(false);
  }
  return result;
}

// True once the robot is on P1; a failure waits for the re-arm.
static bool go_to_p1(bool fresh, const pose_t *pose) {
  const waypoint_t *w = &WAYPOINTS[WP_FINAL_IDX];
  pose_t p1 = {w->x_cm, w->y_cm, w->theta_deg};
  homing_result_t result = go_to_start(&p1, fresh, pose);
  if (result == HOMING_FAILED)
    stop_run(RUN_ABORT);
  return result == HOMING_ARRIVED;
}

static void mode_waypoints_step(bool fresh, const pose_t *pose) {
  if (run_st == RUN_IDLE && go_to_p1(fresh, pose)) {
    path_build_from(&path, WP_FINAL_IDX);
    start_run(pose);
  }

  if (run_st == RUN_RUNNING)
    follow_step(fresh, pose);
}

// Laps are driven continuously, starting at P1. A tone changes the
// direction at any moment: tone A = forward, tone B = reverse. The robot stops,
// rotates in place and carries on around the loop the other way. After each lap
// it waits LAP_PAUSE_MS at P1 and starts the next one in the current direction.
static float build_lap(const pose_t *pose) {
  if (mic_reverse)
    path_build_reverse(&path);
  else
    path_build_from(&path, WP_FINAL_IDX);
  return path_trim_to_pose(&path, pose);
}

// Rebuilds the lap in the current direction and rotates toward it.
static void mic_start_turn(const pose_t *pose) {
  motors_set_speeds(0, 0);
  build_lap(pose);
  turn_start = get_absolute_time();
  mic_phase = MIC_TURN;
}

// True if a tone asked for the other direction (and the turn was started).
static bool mic_tone_flips(const pose_t *pose) {
  int tone = tone_peek();
  tone_clear();
  if (tone == 0 || !pose_usable() || (tone == 2) == mic_reverse)
    return false;

  mic_reverse = (tone == 2);
  printf("[TURN] now going %s\n", mic_reverse ? "reverse" : "forward");
  mic_start_turn(pose);
  return true;
}

static void mode_waypoint_microphone_step(bool fresh, const pose_t *pose) {
  if (mic_phase == MIC_WAIT) {
    tone_clear();
    if (run_st == RUN_IDLE && go_to_p1(fresh, pose)) {
      mic_reverse = false;
      build_lap(pose);
      start_run(pose);
      mic_phase = MIC_RUN;
    }
    return;
  }

  if (mic_phase == MIC_RUN) {
    if (run_st == RUN_IDLE) { // aborted and re-armed
      mic_phase = MIC_WAIT;
      return;
    }
    if (run_st == RUN_RUNNING && mic_tone_flips(pose))
      return;
    if (run_st == RUN_RUNNING)
      follow_step(fresh, pose);
    if (run_st == RUN_DONE) {
      pause_start = get_absolute_time();
      mic_phase = MIC_PAUSE;
      printf("[LAP] done, next lap in %d ms\n", LAP_PAUSE_MS);
    }
    return;
  }

  if (mic_phase == MIC_PAUSE) {
    motors_set_speeds(0, 0);
    if (run_st == RUN_IDLE) { // the robot was moved: start over
      mic_phase = MIC_WAIT;
      return;
    }
    if (mic_tone_flips(pose))
      return;
    if (absolute_time_diff_us(pause_start, get_absolute_time()) <
            LAP_PAUSE_MS * 1000 ||
        !pose_usable())
      return;

    float d = build_lap(pose);
    if (d > START_MAX_DIST_CM) {
      idle_why = "too far from the route";
      run_st = RUN_IDLE;
      mic_phase = MIC_WAIT;
    } else if (fabsf(path_start_heading_error(&path, pose)) >
               START_MAX_HEAD_DEG) {
      turn_start = get_absolute_time();
      mic_phase = MIC_TURN;
    } else {
      start_run(pose);
      mic_phase = MIC_RUN;
    }
    return;
  }

  // MIC_TURN: rotate in place until the new direction is ahead, then run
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
    if (run_st == RUN_RUNNING)
      have_last_follow = false;
    else
      start_run(pose); // the turn started from the pause after a lap
    mic_phase = MIC_RUN;
  } else if (he > 0.0f) {
    motors_set_speeds(-TURN_SPEED, TURN_SPEED); // path is to the left
  } else {
    motors_set_speeds(TURN_SPEED, -TURN_SPEED);
  }
}

static void mode_gray_circle_step(bool fresh, const pose_t *pose) {
  if (gray_parked) {
    circle_step();
    return;
  }

  homing_result_t result = go_to_start(&GRAY_START, fresh, pose);
  if (result == HOMING_BUSY)
    return;

  gray_parked = true;
  if (result == HOMING_ARRIVED && gray_request == GRAY_START_RUN)
    circle_start(gray_r_m, gray_r0_m);
  else if (result == HOMING_ARRIVED && gray_request == GRAY_CALIBRATE)
    circle_calibrate(gray_r0_m);
  gray_request = GRAY_WAIT;
}

static void gray_go(gray_request_t request) {
  circle_stop("new request");
  motors_set_speeds(0, 0);
  gray_request = request;
  gray_parked = homing = false;
}

// ---- Public API ------------------------------------------------------------
const char *modes_name(follower_mode_t m) {
  switch (m) {
  case MODE_IDLE:
    return "IDLE";
  case MODE_WAYPOINTS:
    return "WAYPOINTS";
  case MODE_WAYPOINT_MICROPHONE:
    return "WAYPOINT_MICROPHONE";
  case MODE_GRAY_CIRCLE:
    return "GRAY_CIRCLE";
  case MODE_COUNT:
    break;
  }
  return "?";
}

void modes_gray_start(float r_m, float r0_m) {
  gray_r_m = r_m;
  gray_r0_m = r0_m;
  gray_go(GRAY_START_RUN);
}

void modes_gray_calibrate(float r0_m) {
  gray_r0_m = r0_m;
  gray_go(GRAY_CALIBRATE);
}

void modes_gray_stop(void) {
  circle_stop("user");
  motors_set_speeds(0, 0);
  gray_request = GRAY_WAIT;
  gray_parked = true;
  homing = false;
  yellow_led(false);
}

void modes_reset(void) {
  circle_stop("mode change");
  mic_phase = MIC_WAIT;
  mic_reverse = false;
  tone_clear();
  run_st = RUN_IDLE;
  idle_why = "waiting for pose";
  homing = gray_parked = false;
  gray_request = GRAY_WAIT;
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
  case MODE_WAYPOINTS:
    mode_waypoints_step(fresh, pose);
    break;
  case MODE_WAYPOINT_MICROPHONE:
    mode_waypoint_microphone_step(fresh, pose);
    break;
  case MODE_GRAY_CIRCLE:
    mode_gray_circle_step(fresh, pose);
    break;
  case MODE_COUNT:
    break;
  }
}

void modes_print_status(follower_mode_t m) {
  if (m == MODE_GRAY_CIRCLE) {
    if (gray_parked)
      circle_print_status();
    else
      printf("HOMING | %s\n", homing_status());
    return;
  }
  if (m != MODE_IDLE && run_st != RUN_RUNNING) {
    static const char *names[] = {"IDLE", "RUN", "DONE", "ABORT"};
    printf("%s %s%s\n", names[run_st], run_st == RUN_IDLE ? "| " : "",
           run_st == RUN_IDLE ? idle_why : "");
  }
}
