#include "circle.h"
#include "buzzer.h"
#include "encoder.h"
#include "motors.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "pose.h"
#include "reflect.h"
#include <math.h>
#include <stdio.h>

// Geometry from the EncoderCount calibration
#define COUNTS_PER_METER 8535.0f
#define COUNTS_PER_90_DEG 631.0f
#define TRACK_M (4.0f * COUNTS_PER_90_DEG / (3.14159265f * COUNTS_PER_METER))
#define SENSOR_AHEAD_M 0.045f // axle to sensor row, TODO: measure

// Gray square in the camera frame (m); the white corner is bottom right
#define SQUARE_X_MIN_M -0.60f
#define SQUARE_X_MAX_M 0.60f
#define SQUARE_Y_MIN_M -1.20f
#define SQUARE_Y_MAX_M 0.0f
#define CORNER_X_M SQUARE_X_MAX_M
#define CORNER_Y_M SQUARE_Y_MIN_M

// Mission limits
#define R_TARGET_MIN_M 0.30f
#define R_TARGET_MAX_M 1.10f
#define START_R_DEFAULT_M 0.10f
#define START_ANGLE_DEG 45.0f // start on the diagonal
#define EDGE_MARGIN_M 0.06f // the arc ends this close to an edge
// extra encoder sweep, so the camera or the white floor ends the arc first
#define SWEEP_SLACK_DEG 20.0f
#define CAL_END_R_M 1.10f
#define CAL_STEP_M 0.05f

// Control
#define TICK_MS 10
#define SETTLE_MS 300
#define V_SEEK 1500
#define V_ARC 1400
#define V_PIVOT 1800 // pivots need more torque than straight driving
#define V_PIVOT_SLOW 1300
#define V_CAL 900
#define V_SLOW 600
#define STALL_MS 250 // stall check period
#define STALL_MIN_M 0.002f
#define BOOST_STEP 250
#define BOOST_MAX 2500
#define PIVOT_TIMEOUT_MS 8000
#define STALL_ABORT_CHECKS 6 // stalled checks at full boost before aborting
#define RAMP_STEP 120
#define KP_HEADING 3000.0f // speed per rad of heading error
#define KP_PIVOT 20000.0f  // speed per metre of pivot asymmetry
#define GRAY_LOST_MS 300

// Gray hold: on the arc, steer so the gray stays as it was at the start
#define KP_GRAY 3.0f           // rad of heading per metre of radial error
#define KI_GRAY 6.0f           // rad per (metre of error x metre driven)
#define PSI_MAX_RAD 0.30f      // largest heading correction
#define ERR_MAX_M 0.06f        // larger errors are treated as this
#define ERR_FILTER_K 0.15f
#define SLOPE_WINDOW_M 0.25f   // last part of the seek used to fit the slope
#define SLOPE_DEFAULT 0.15f    // normalized gray per metre of radius
#define SLOPE_MIN 0.05f
#define SLOPE_MAX 0.60f
#define WHITE_DROP_M 0.15f     // this much whiter than the reference = outside
#define WHITE_TICKS 5

typedef enum {
  CS_IDLE,
  CS_AIM,      // turn in place toward the target radius on the diagonal
  CS_SEEK,     // straight to that point
  CS_TURN,     // turn left onto the arc (about 90 deg)
  CS_ARC_OUT,  // CCW arc to the far edge
  CS_ARC_BACK, // same arc in reverse to the near edge
  CS_DONE,
  CS_ABORT,
  CS_CALIBRATE,
} circle_state_t;

typedef struct {
  int32_t l0, r0; // encoder counts at segment start
  float th_ref;   // reference heading (rad)
  float s_prev;   // centre distance at the previous tick (m)
  absolute_time_t start;
  absolute_time_t stall_check;
  float travel_prev;
  int32_t boost; // extra speed while stalled
  int stalled_at_max;
} segment_t;

static circle_state_t st = CS_IDLE;
static circle_state_t after_settle = CS_IDLE;
static absolute_time_t settle_until;
static bool settling = false;

static gray_state_t g;
static absolute_time_t last_gray_ok;

static float r_target = 0.6f; // S3 radius to follow (m)
static float start_r = START_R_DEFAULT_M;
static float rc = 0.6f; // axle-centre radius of the arc (m)
static float sweep_out = 0.0f;
static float sweep_back = 0.0f;
static float seek_dist = 0.0f; // axle travel of the seek (m)
static float aim_angle = 0.0f; // turn before the seek (rad, + = left)
static float turn_angle = 0.0f; // turn after it, onto the arc (rad)

// Gray reference, measured on every run
static float slope = SLOPE_DEFAULT; // how fast the gray changes with radius
static float fit_n, fit_x, fit_y, fit_xx, fit_xy; // least squares sums
static float ref_sum;
static int ref_count;
static float n_ref;
static float err_filt, err_integ, psi;
static bool on_gray; // the reference level was seen on this segment
static int white_count;
static float swept_done = 0.0f;
static float swept_now = 0.0f;

static segment_t seg;
static int32_t cmd_left = 0, cmd_right = 0;
static bool muted = false;
static absolute_time_t finish_tone_until;

static gray_cal_pt_t cal_tab[GRAY_TABLE_MAX];
static int cal_n = 0;
static float cal_bin_end = 0.0f;
static float cal_sum = 0.0f;
static int cal_count = 0;

static absolute_time_t next_tick;

static const char *names[] = {"IDLE",    "AIM",      "SEEK", "TURN",
                              "ARC_OUT", "ARC_BACK", "DONE", "ABORT",
                              "CALIBRATE"};

static int32_t clamp_i(int32_t v, int32_t lo, int32_t hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static int32_t ramp(int32_t cur, int32_t target) {
  return cur + clamp_i(target - cur, -RAMP_STEP, RAMP_STEP);
}

static void drive(int32_t left, int32_t right) {
  cmd_left = ramp(cmd_left, clamp_i(left, -MOTORS_MAX_SPEED, MOTORS_MAX_SPEED));
  cmd_right = ramp(cmd_right, clamp_i(right, -MOTORS_MAX_SPEED, MOTORS_MAX_SPEED));
  motors_set_speeds(cmd_left, cmd_right);
}

static void halt(void) {
  cmd_left = cmd_right = 0;
  motors_set_speeds(0, 0);
}

static void seg_begin(void) {
  encoder_get_counts(&seg.l0, &seg.r0);
  seg.th_ref = 0.0f;
  seg.s_prev = 0.0f;
  seg.start = get_absolute_time();
  seg.stall_check = make_timeout_time_ms(STALL_MS);
  seg.travel_prev = 0.0f;
  seg.boost = 0;
  seg.stalled_at_max = 0;
}

// Boosts speed while stalled; false = give up (stuck at full boost or timeout).
static bool seg_watchdog(float sl, float sr, uint32_t timeout_ms) {
  if (time_reached(seg.stall_check)) {
    seg.stall_check = make_timeout_time_ms(STALL_MS);
    float travel = fabsf(sl) + fabsf(sr);
    if (travel - seg.travel_prev < STALL_MIN_M) {
      if (seg.boost < BOOST_MAX) {
        seg.boost += BOOST_STEP;
        printf("[GRAY] wheels stalled, boost +%ld\n", (long)seg.boost);
      } else {
        seg.stalled_at_max++;
      }
    } else {
      seg.stalled_at_max = 0;
      if (seg.boost > 0)
        seg.boost -= BOOST_STEP / 2;
    }
    seg.travel_prev = travel;
  }
  if (seg.stalled_at_max >= STALL_ABORT_CHECKS)
    return false;
  return timeout_ms == 0 ||
         absolute_time_diff_us(seg.start, get_absolute_time()) <
             (int64_t)timeout_ms * 1000;
}

static void abort_mission(const char *why) {
  halt();
  settling = false;
  st = CS_ABORT;
  printf("[GRAY] ABORT: %s\n", why);
}

static void seg_read(float *sl, float *sr) {
  int32_t l, r;
  encoder_get_counts(&l, &r);
  *sl = (float)(l - seg.l0) / COUNTS_PER_METER;
  *sr = (float)(r - seg.r0) / COUNTS_PER_METER;
}

// Stop, wait SETTLE_MS, then enter `next`.
static void finish_segment(circle_state_t next) {
  halt();
  settling = true;
  after_settle = next;
  settle_until = make_timeout_time_ms(SETTLE_MS);
}

static void enter(circle_state_t s) {
  st = s;
  seg_begin();
  if (s == CS_ARC_OUT)
    psi = 0.0f;
  if (s == CS_ARC_BACK)
    seg.th_ref = -psi; // the correction in use is not part of the tangent
  err_filt = err_integ = psi = 0.0f;
  on_gray = false;
  white_count = 0;
  printf("[GRAY] -> %s\n", names[s]);
}

static float deg(float rad) { return rad * 57.2957795f; }
static float rad(float d) { return d * 0.0174532925f; }

// Straight line with encoder heading hold; true when `dist` is done.
static bool step_straight(float dist, int32_t v) {
  float sl, sr;
  seg_read(&sl, &sr);
  float s = 0.5f * (sl + sr);
  if (s >= dist)
    return true;
  float th = (sr - sl) / TRACK_M;
  if (dist - s < 0.05f && v > V_SLOW)
    v = V_SLOW;
  if (!seg_watchdog(sl, sr, 0)) {
    abort_mission("wheels stuck while driving straight");
    return false;
  }
  v += seg.boost;
  float diff = KP_HEADING * (seg.th_ref - th);
  drive(v - (int32_t)diff, v + (int32_t)diff);
  return false;
}

// In-place turn by `angle` rad, dir = +1 left (CCW), -1 right.
static bool step_pivot(float angle, int dir) {
  float sl, sr;
  seg_read(&sl, &sr);
  float th = (sr - sl) / TRACK_M;
  float remaining = angle - dir * th;
  if (remaining <= 0.0f)
    return true;
  if (!seg_watchdog(sl, sr, PIVOT_TIMEOUT_MS)) {
    printf("[GRAY] pivot reached %.0f of %.0f deg\n", (double)deg(dir * th),
           (double)deg(angle));
    abort_mission("pivot timed out");
    return false;
  }
  int32_t v = (remaining < rad(15.0f) ? V_PIVOT_SLOW : V_PIVOT) + seg.boost;
  float c = KP_PIVOT * (sl + sr); // keep both wheels equal and opposite
  float c_max = 0.4f * (float)v;
  if (c > c_max)
    c = c_max;
  if (c < -c_max)
    c = -c_max;
  drive(-dir * v - (int32_t)c, dir * v - (int32_t)c);
  return false;
}

// ---- Gray reference --------------------------------------------------------
// All five sensors, so the average always mixes them the same way.
static bool gray_complete(void) { return g.valid && g.timeout_mask == 0; }

static void gray_reset(void) {
  fit_n = fit_x = fit_y = fit_xx = fit_xy = 0.0f;
  ref_sum = 0.0f;
  ref_count = 0;
  slope = SLOPE_DEFAULT;
}

// The seek drives radially, so it shows how the gray changes with the radius.
static void slope_sample(float travelled) {
  if (!gray_complete() || travelled < seek_dist - SLOPE_WINDOW_M)
    return;
  fit_n += 1.0f;
  fit_x += travelled;
  fit_y += g.n_avg;
  fit_xx += travelled * travelled;
  fit_xy += travelled * g.n_avg;
}

static void slope_finish(void) {
  float den = fit_n * fit_xx - fit_x * fit_x;
  float k = den > 1e-6f ? (fit_n * fit_xy - fit_x * fit_y) / den : 0.0f;
  if (k >= SLOPE_MIN && k <= SLOPE_MAX)
    slope = k;
  printf("[GRAY] slope %.3f per m (fit %.3f)\n", (double)slope, (double)k);
}

// Radial error in metres from the gray alone: positive = too far (darker).
static float gray_error(void) { return (g.n_avg - n_ref) / slope; }

// ---- Edges of the square ---------------------------------------------------
typedef enum { EDGE_NONE = 0, EDGE_LEFT = 1, EDGE_RIGHT = 2, EDGE_TOP = 4,
               EDGE_BOTTOM = 8 } edge_t;

// Edges the robot centre is close to or beyond, according to the camera.
static int camera_edges(void) {
  if (!pose_usable())
    return EDGE_NONE;
  pose_t p = current_pose();
  float x = p.x_cm / 100.0f, y = p.y_cm / 100.0f;
  int edges = EDGE_NONE;
  if (x < SQUARE_X_MIN_M + EDGE_MARGIN_M)
    edges |= EDGE_LEFT;
  if (x > SQUARE_X_MAX_M - EDGE_MARGIN_M)
    edges |= EDGE_RIGHT;
  if (y > SQUARE_Y_MAX_M - EDGE_MARGIN_M)
    edges |= EDGE_TOP;
  if (y < SQUARE_Y_MIN_M + EDGE_MARGIN_M)
    edges |= EDGE_BOTTOM;
  return edges;
}

// The floor outside is white. Only trusted after the reference gray was seen.
static bool sees_white(void) {
  if (!on_gray || !gray_complete() || gray_error() > -WHITE_DROP_M) {
    white_count = 0;
    return false;
  }
  return ++white_count >= WHITE_TICKS;
}

// Arc around the corner, dir = +1 CCW (centre on the left), -1 CW.
// v < 0 drives the same circle in reverse (used to come back along the arc
// without turning around). The encoders give the circle's curvature; the gray
// error turns the heading toward or away from the corner (PI), so the robot
// stays on the gray level it started on. `edges` are the ones that end the arc.
static bool step_arc(float sweep, int dir, int32_t v, int edges) {
  float sl, sr;
  seg_read(&sl, &sr);
  float th = (sr - sl) / TRACK_M;
  swept_now = (v >= 0 ? 1 : -1) * dir * th;
  if (swept_now >= sweep) {
    printf("[GRAY] arc end: encoder sweep\n");
    return true;
  }
  if (camera_edges() & edges) {
    printf("[GRAY] arc end: edge of the square (camera)\n");
    return true;
  }
  if (sees_white()) {
    printf("[GRAY] arc end: white floor\n");
    return true;
  }
  if (!seg_watchdog(sl, sr, 0)) {
    abort_mission("wheels stuck on the arc");
    return false;
  }
  v += (v >= 0 ? seg.boost : -seg.boost);

  float s = 0.5f * (sl + sr);
  float ds = s - seg.s_prev;
  seg.th_ref += dir * ds / rc;
  seg.s_prev = s;

  if (gray_complete()) {
    float err = gray_error();
    if (fabsf(err) < ERR_MAX_M)
      on_gray = true;
    err = fminf(fmaxf(err, -ERR_MAX_M), ERR_MAX_M);
    err_filt += ERR_FILTER_K * (err - err_filt);
    err_integ += KI_GRAY * err_filt * fabsf(ds);
    err_integ = fminf(fmaxf(err_integ, -PSI_MAX_RAD), PSI_MAX_RAD);
  }
  // too far: head toward the centre, which is the opposite turn in reverse
  psi = KP_GRAY * err_filt + err_integ;
  psi = fminf(fmaxf(psi, -PSI_MAX_RAD), PSI_MAX_RAD);
  psi *= dir * (v >= 0 ? 1.0f : -1.0f);

  float k = dir * TRACK_M / (2.0f * rc);
  float diff = KP_HEADING * (seg.th_ref + psi - th);
  drive((int32_t)(v * (1.0f - k) - diff), (int32_t)(v * (1.0f + k) + diff));
  return false;
}

// ---- Calibration sweep -----------------------------------------------------
static void cal_sample(void) {
  float sl, sr;
  seg_read(&sl, &sr);
  float r_s3 = start_r + 0.5f * (sl + sr);
  if (g.valid) {
    cal_sum += g.n_avg;
    cal_count++;
  }
  if (r_s3 >= cal_bin_end) {
    if (cal_count > 0 && cal_n < GRAY_TABLE_MAX) {
      cal_tab[cal_n].n = cal_sum / cal_count;
      cal_tab[cal_n].r_m = cal_bin_end - 0.5f * CAL_STEP_M;
      printf("[CAL] r=%.3f m n=%.4f (%d samples)\n", (double)cal_tab[cal_n].r_m,
             (double)cal_tab[cal_n].n, cal_count);
      cal_n++;
    }
    cal_sum = 0.0f;
    cal_count = 0;
    cal_bin_end += CAL_STEP_M;
  }
}

// ---- Commands --------------------------------------------------------------
static float wrap_rad(float a) { return atan2f(sinf(a), cosf(a)); }

// Where the robot really is, from the camera: sensor radius and how far its
// heading is from straight out of the corner. False without a pose.
static bool camera_start(float *sensor_r, float *heading_err) {
  if (!pose_usable())
    return false;
  pose_t p = current_pose();
  float dx = p.x_cm / 100.0f - CORNER_X_M, dy = p.y_cm / 100.0f - CORNER_Y_M;
  *sensor_r = sqrtf(dx * dx + dy * dy) + SENSOR_AHEAD_M;
  *heading_err = wrap_rad(atan2f(dy, dx) - rad(p.theta_deg));
  return true;
}

// Aims at the point of the diagonal where the arc begins, so that a start
// pose that is a few centimetres off does not move the arc. Without a camera
// pose, assumes the robot is on the diagonal at r0, facing out.
static void plan_seek(float r0) {
  float diagonal = rad(180.0f - START_ANGLE_DEG); // out of the corner
  if (!pose_usable()) {
    start_r = r0 > 0.0f ? r0 : START_R_DEFAULT_M;
    seek_dist = rc - (start_r - SENSOR_AHEAD_M);
    aim_angle = 0.0f;
    turn_angle = rad(90.0f);
    return;
  }
  pose_t p = current_pose();
  float x = p.x_cm / 100.0f, y = p.y_cm / 100.0f;
  float dx = CORNER_X_M + rc * cosf(diagonal) - x;
  float dy = CORNER_Y_M + rc * sinf(diagonal) - y;
  float bearing = atan2f(dy, dx);
  start_r = hypotf(x - CORNER_X_M, y - CORNER_Y_M) + SENSOR_AHEAD_M;
  seek_dist = hypotf(dx, dy);
  aim_angle = wrap_rad(bearing - rad(p.theta_deg));
  // the arc starts heading 90 degrees left of the diagonal
  turn_angle = wrap_rad(diagonal + rad(90.0f) - bearing);
}

void circle_start(float target, float start) {
  if (target < R_TARGET_MIN_M || target > R_TARGET_MAX_M) {
    printf("[GRAY] target %.2f m out of range [%.2f, %.2f]\n", (double)target,
           (double)R_TARGET_MIN_M, (double)R_TARGET_MAX_M);
    return;
  }
  r_target = target;
  rc = sqrtf(r_target * r_target - SENSOR_AHEAD_M * SENSOR_AHEAD_M);
  plan_seek(start);
  if (start_r > target - 0.02f || seek_dist < 0.03f) {
    printf("[GRAY] already at r=%.3f m, too far out for %.2f m\n",
           (double)start_r, (double)target);
    return;
  }
  float margin = asinf(fminf(EDGE_MARGIN_M / rc, 0.9f));
  float phi_max = rad(90.0f) - margin + rad(SWEEP_SLACK_DEG);
  sweep_out = fmaxf(phi_max - rad(START_ANGLE_DEG), 0.0f);
  sweep_back = rad(90.0f) + rad(SWEEP_SLACK_DEG);
  swept_done = swept_now = 0.0f;
  gray_reset();
  printf("[GRAY] START target r=%.3f m (sensor at %.3f m): aim %.1f deg, drive "
         "%.3f m, turn %.1f deg\n",
         (double)r_target, (double)start_r, (double)deg(aim_angle),
         (double)seek_dist, (double)deg(turn_angle));
  settling = false;
  yellow_led(true);
  enter(CS_AIM);
}

void circle_calibrate(float start) {
  float heading = 0.0f;
  if (!camera_start(&start, &heading) && start <= 0.0f)
    start = START_R_DEFAULT_M;
  start_r = start;
  cal_n = 0;
  cal_sum = 0.0f;
  cal_count = 0;
  cal_bin_end = start_r + CAL_STEP_M;
  printf("[GRAY] CALIBRATE from r=%.3f m to %.2f m along the diagonal\n",
         (double)start_r, (double)CAL_END_R_M);
  settling = false;
  yellow_led(true);
  enter(CS_CALIBRATE);
  seg.th_ref = heading;
}

void circle_stop(const char *why) {
  halt();
  settling = false;
  if (st != CS_IDLE && st != CS_DONE && st != CS_ABORT)
    printf("[GRAY] STOP (%s)\n", why);
  st = CS_IDLE;
  yellow_led(false);
  buzzer_off();
}

void circle_set_muted(bool mute) {
  muted = mute;
  printf("[GRAY] buzzer %s\n", muted ? "muted" : "on");
}

// ---- Buzzer ----------------------------------------------------------------
static void update_buzzer(void) {
  if (!time_reached(finish_tone_until)) {
    buzzer_tone(1568); // G6: mission finished
    return;
  }
  if (muted || !g.valid || st == CS_ABORT)
    buzzer_off();
  else
    buzzer_tone(buzzer_band_hz(g.band));
}

// ---- Public ----------------------------------------------------------------
void circle_init(void) {
  reflect_init();
  buzzer_init();
  encoder_init();
  next_tick = get_absolute_time();
  last_gray_ok = get_absolute_time();
  finish_tone_until = get_absolute_time();
}

void circle_step(void) {
  if (!time_reached(next_tick))
    return;
  next_tick = make_timeout_time_ms(TICK_MS);

  if (reflect_update(&g))
    last_gray_ok = get_absolute_time();
  bool moving = st != CS_IDLE && st != CS_DONE && st != CS_ABORT;
  if (moving && absolute_time_diff_us(last_gray_ok, get_absolute_time()) >
                    GRAY_LOST_MS * 1000) {
    halt();
    st = CS_ABORT;
    settling = false;
    yellow_led(false);
    printf("[GRAY] ABORT: reflectance sensors not reading (lifted or off the "
           "terrain?)\n");
  }

  if (settling) {
    // standing on the target radius: this is the gray to hold
    if (after_settle == CS_ARC_OUT && gray_complete()) {
      ref_sum += g.n_avg;
      ref_count++;
    }
    if (time_reached(settle_until)) {
      if (after_settle == CS_ARC_OUT) {
        if (ref_count == 0) {
          abort_mission("no gray reading for the reference");
          return;
        }
        n_ref = ref_sum / ref_count;
        printf("[GRAY] holding gray n=%.4f\n", (double)n_ref);
      }
      settling = false;
      enter(after_settle);
    }
  } else {
    switch (st) {
    case CS_AIM:
      if (step_pivot(fabsf(aim_angle), aim_angle >= 0.0f ? 1 : -1))
        finish_segment(CS_SEEK);
      break;
    case CS_SEEK: {
      float sl, sr;
      seg_read(&sl, &sr);
      slope_sample(0.5f * (sl + sr));
      if (step_straight(seek_dist, V_SEEK)) {
        printf("[GRAY] reached r=%.3f m\n", (double)r_target);
        slope_finish();
        finish_segment(CS_TURN);
      }
      break;
    }
    case CS_TURN:
      if (step_pivot(fabsf(turn_angle), turn_angle >= 0.0f ? 1 : -1))
        finish_segment(CS_ARC_OUT);
      break;
    case CS_ARC_OUT:
      // forward from the diagonal toward the bottom edge
      if (step_arc(sweep_out, +1, V_ARC,
                   EDGE_BOTTOM | EDGE_LEFT | EDGE_TOP)) {
        swept_done += swept_now;
        swept_now = 0.0f;
        printf("[GRAY] %.1f deg swept\n", (double)deg(swept_done));
        finish_segment(CS_ARC_BACK);
      }
      break;
    case CS_ARC_BACK:
      // Same circle, driven in reverse: no 180 deg turn whose error would
      // bend the whole way back.
      // then back toward the right edge
      if (step_arc(sweep_back, +1, -V_ARC, EDGE_RIGHT | EDGE_TOP)) {
        swept_done += swept_now;
        swept_now = 0.0f;
        halt();
        st = CS_DONE;
        yellow_led(false);
        finish_tone_until = make_timeout_time_ms(400);
        printf("[DONE] arc of r=%.3f m, %.1f deg in total\n", (double)r_target,
               (double)deg(swept_done));
      }
      break;
    case CS_CALIBRATE: {
      cal_sample();
      float d = CAL_END_R_M - start_r;
      if (step_straight(d, V_CAL)) {
        halt();
        st = CS_DONE;
        yellow_led(false);
        finish_tone_until = make_timeout_time_ms(400);
        if (cal_n >= 2) {
          gray_set_table(cal_tab, cal_n);
          gray_print_table();
        } else {
          printf("[CAL] not enough samples, table unchanged\n");
        }
      }
      break;
    }
    case CS_IDLE:
    case CS_DONE:
    case CS_ABORT:
      halt();
      break;
    }
  }

  // Yellow LED on while moving (re-applied every tick: mode changes clear it).
  yellow_led(st != CS_IDLE && st != CS_DONE && st != CS_ABORT);
  update_buzzer();
}

void circle_print_status(void) {
  if (st == CS_ARC_OUT || st == CS_ARC_BACK)
    printf("hold n=%.4f err=%+.1f cm | ", (double)n_ref,
           (double)(gray_error() * 100.0f));
  printf("%s | t=%u %u %u %u %u us | n=%.3f r=%.3f m band=%d", names[st],
         (unsigned)g.t_us[0], (unsigned)g.t_us[1], (unsigned)g.t_us[2],
         (unsigned)g.t_us[3], (unsigned)g.t_us[4], (double)g.n_avg,
         (double)g.r_m, g.band);
  if (g.fit_ok)
    printf(" alpha=%.0f", (double)g.alpha_deg);
  if (g.timeout_mask)
    printf(" timeout=0x%02X", (unsigned)g.timeout_mask);
  printf("\n");
}
