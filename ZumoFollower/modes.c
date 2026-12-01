#include "modes.h"
#include "motors.h"
#include "path.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "pose.h"
#include <math.h>
#include <stdio.h>

#define A_DISTANCE_CM 50.0f
#define START_MAX_DIST_CM 15.0f
#define START_MAX_HEAD_DEG 60.0f
#define MAX_XTRACK_CM 25.0f
// after DONE/ABORT, re-arm if the robot is moved more than this or the pose is
// lost
#define REARM_MOVE_CM 20.0f

// Waypoint check mode: slow run that stops at every waypoint so you can see
// how far the robot is from the real marker.
#define CHECK_SPEED 1000.0f
#define CHECK_PAUSE_MS 1500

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
static bool check_mode = false;
static bool pausing = false;
static absolute_time_t pause_until;
static int chk_next = 1;
static const char *idle_why = "waiting for pose";

static float run_time_s(void) {
  return absolute_time_diff_us(run_start, get_absolute_time()) / 1e6f;
}

static void start_run(const pose_t *pose) {
  start_pose = *pose;
  run_start = get_absolute_time();
  have_last_follow = false;
  pausing = false;
  chk_next = 1;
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

// Check mode: true (and prints the offset to the table) once the robot has
// passed the next waypoint's vertex on the path.
static bool check_vertex_passed(const pose_t *pose) {
  if (chk_next >= path.wp_n)
    return false;
  int k = path.wp_seq[chk_next];
  if (path.idx < path.wp_vertex[k])
    return false;
  const waypoint_t *w = &WAYPOINTS[k];
  float dx = pose->x_cm - w->x_cm, dy = pose->y_cm - w->y_cm;
  float dth = pose->theta_deg - w->theta_deg;
  while (dth > 180.0f)
    dth -= 360.0f;
  while (dth <= -180.0f)
    dth += 360.0f;
  printf("[CHECK P%d] robot=(%.1f, %.1f, %.1f) table=(%.1f, %.1f, %.1f) "
         "off=(dx %.1f, dy %.1f, dist %.1f cm, dth %.1f deg)\n",
         w->id, (double)pose->x_cm, (double)pose->y_cm,
         (double)pose->theta_deg, (double)w->x_cm, (double)w->y_cm,
         (double)w->theta_deg, (double)dx, (double)dy,
         (double)hypotf(dx, dy), (double)dth);
  chk_next++;
  return true;
}

// One control step while RUNNING. Call every loop; it only computes a new
// command when a fresh pose arrived, and stops the motors if the pose is lost.
static void follow_step(bool fresh, const pose_t *pose) {
  if (!pose_usable()) {
    motors_set_speeds(0, 0);
    return;
  }
  if (pausing) {
    if (!time_reached(pause_until)) {
      motors_set_speeds(0, 0);
      return;
    }
    pausing = false;
    have_last_follow = false;
    path.v_cmd = START_SPEED;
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
  } else if (check_mode && check_vertex_passed(pose)) {
    motors_set_speeds(0, 0);
    pausing = true;
    pause_until = make_timeout_time_ms(CHECK_PAUSE_MS);
  } else {
    motors_set_speeds(cmd.left, cmd.right);
  }
}

// ---- Modes ---------------------------------------------------------------
static void mode_idle_step(void) { motors_set_speeds(0, 0); }

// Closed-loop straight line: A_DISTANCE_CM along +y from the pose at start.
static void mode_drive_50cm_step(bool fresh, const pose_t *pose) {
  check_mode = false;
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

static void waypoint_run_step(bool fresh, const pose_t *pose, bool check) {
  check_mode = check;
  if (run_st == RUN_IDLE) {
    if (!pose_usable()) {
      idle_why = "no camera pose";
      return;
    }
    float d;
    int k = path_nearest_wp(pose, &d);
    path_build_from(&path, k);
    if (check)
      path.v_max = CHECK_SPEED;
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

static void mode_waypoints_step(bool fresh, const pose_t *pose) {
  waypoint_run_step(fresh, pose, false);
}

static void mode_waypoint_check_step(bool fresh, const pose_t *pose) {
  waypoint_run_step(fresh, pose, true);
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
  case MODE_WAYPOINT_CHECK:
    return "WAYPOINT_CHECK";
  }
  return "?";
}

void modes_reset(void) {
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
  case MODE_WAYPOINT_CHECK:
    mode_waypoint_check_step(fresh, pose);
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
