#include "circle.h"
#include "buzzer.h"
#include "encoder.h"
#include "motors.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "reflect.h"
#include <math.h>
#include <stdio.h>

// ---- Geometry (EncoderCount calibration) -----------------------------------
#define COUNTS_PER_METER 8535.0f
#define COUNTS_PER_90_DEG 631.0f
// Effective wheel track from the in-place 90 deg turn: 4*631/(pi*8535).
#define TRACK_M (4.0f * COUNTS_PER_90_DEG / (3.14159265f * COUNTS_PER_METER))
// Distance from the wheel axle to the sensor row. TODO: measure on the robot.
#define SENSOR_AHEAD_M 0.045f

// ---- Mission limits ---------------------------------------------------------
#define R_TARGET_MIN_M 0.30f
#define R_TARGET_MAX_M 1.30f
#define START_R_DEFAULT_M 0.10f
#define START_ANGLE_DEG 45.0f // the operator starts on the diagonal
#define EDGE_MARGIN_M 0.06f   // keep the robot this far from the terrain edges
#define CAL_END_R_M 1.35f
#define CAL_STEP_M 0.05f

// ---- Control ---------------------------------------------------------------
#define TICK_MS 10
#define STATUS_PERIOD_MS 200
#define PRINT_PERIOD_MS 250
#define SETTLE_MS 300
#define V_SEEK 1500
#define V_ARC 1400
#define V_PIVOT 1800 // skid-steer pivots need more torque than driving straight
#define V_PIVOT_SLOW 1300
#define V_CAL 900
#define V_SLOW 600
// If the wheels barely move for STALL_MS, add BOOST_STEP to the speed
// (up to BOOST_MAX). A pivot gives up after PIVOT_TIMEOUT_MS; any segment
// gives up after STALL_ABORT_CHECKS stall checks in a row at full boost.
#define STALL_MS 250
#define STALL_MIN_M 0.002f
#define BOOST_STEP 250
#define BOOST_MAX 2500
#define PIVOT_TIMEOUT_MS 8000
#define STALL_ABORT_CHECKS 6
#define ACCEL_STEP 120      // max speed change per tick
#define KP_HEADING 3000.0f  // speed units per rad of heading error
#define KP_PIVOT 20000.0f   // speed units per metre of pivot asymmetry
#define KG_GRAY 0.20f       // metres of arc radius per metre of gray error
#define GRAY_CORR_MAX_M 0.10f
#define GRAY_CORR_MAX_FRAC 0.08f // ...and at most this fraction of the radius
#define R_FILTER_K 0.10f    // slow filter of the gray radius for the arc
#define GRAY_LOST_MS 300

typedef struct {
  int32_t l0, r0;   // encoder counts at segment start
  float th_ref;     // reference heading change (rad)
  float s_prev;     // centre distance at the previous tick (m)
  absolute_time_t start;
  absolute_time_t stall_check;
  float travel_prev; // |left| + |right| distance at the last stall check
  int32_t boost;     // extra speed added while the wheels are stalled
  int stalled_at_max; // stall checks in a row with the boost already maxed
} segment_t;

static circle_state_t st = CS_IDLE;
static circle_state_t after_settle = CS_IDLE;
static absolute_time_t settle_until;
static bool settling = false;

static gray_state_t g;
static float r_filt = 0.0f;
static absolute_time_t last_gray_ok;

static float r_target = 0.6f;   // S3 radius to follow (m)
static float start_r = START_R_DEFAULT_M;
static float rc = 0.6f;         // axle-centre radius of the arc (m)
static float sweep_out = 0.0f;  // rad
static float sweep_back = 0.0f; // rad
static float swept_done = 0.0f; // rad, finished arc segments
static float swept_now = 0.0f;  // rad, current arc segment

static segment_t seg;
static int32_t cmd_left = 0, cmd_right = 0;
static bool muted = false;
static absolute_time_t finish_tone_until;

// Calibration sweep
static gray_cal_pt_t cal_tab[GRAY_TABLE_MAX];
static int cal_n = 0;
static float cal_bin_end = 0.0f;
static float cal_sum = 0.0f;
static int cal_count = 0;

static absolute_time_t next_tick, next_status, next_print;
static uint8_t status_seq = 0;

static const char *names[] = {"IDLE", "SEEK",  "TURN",  "ARC_OUT",  "PIVOT",
                              "ARC_BACK", "DONE", "ABORT", "CALIBRATE"};

const char *circle_state_name(void) { return names[st]; }

// ---- Helpers ---------------------------------------------------------------
static int32_t clamp_i(int32_t v, int32_t lo, int32_t hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static int32_t ramp(int32_t cur, int32_t target) {
  return cur + clamp_i(target - cur, -ACCEL_STEP, ACCEL_STEP);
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

// Raises seg.boost while the wheels are not turning (tracks stuck or
// slipping). Returns false when the segment must be given up: stuck even at
// full boost, or longer than timeout_ms (0 = no time limit).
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
        seg.boost -= BOOST_STEP / 2; // ease off once it moves again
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

// Stop, wait SETTLE_MS, then enter `next` with a fresh segment.
static void finish_segment(circle_state_t next) {
  halt();
  settling = true;
  after_settle = next;
  settle_until = make_timeout_time_ms(SETTLE_MS);
}

static void enter(circle_state_t s) {
  st = s;
  seg_begin();
  printf("[GRAY] -> %s\n", names[s]);
}

static float deg(float rad) { return rad * 57.2957795f; }
static float rad(float d) { return d * 0.0174532925f; }

// ---- Segment controllers ---------------------------------------------------
// Straight line, heading held by the encoders. Returns true when `dist` done.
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
  float diff = KP_HEADING * (0.0f - th);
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
  // Both wheels should travel equal and opposite; limit the correction so it
  // never cancels the turn itself.
  float c = KP_PIVOT * (sl + sr);
  float c_max = 0.4f * (float)v;
  if (c > c_max)
    c = c_max;
  if (c < -c_max)
    c = -c_max;
  drive(-dir * v - (int32_t)c, dir * v - (int32_t)c);
  return false;
}

// Arc around the corner, dir = +1 CCW (centre on the left), -1 CW.
// v < 0 drives the same circle in reverse (used to come back along the arc
// without turning around). The heading reference integrates ds / rc_cmd, and
// rc_cmd is nudged by the gray radius so the row stays on the target gray.
static bool step_arc(float sweep, int dir, int32_t v) {
  float sl, sr;
  seg_read(&sl, &sr);
  float th = (sr - sl) / TRACK_M;
  swept_now = (v >= 0 ? 1 : -1) * dir * th;
  if (swept_now >= sweep)
    return true;
  if (!seg_watchdog(sl, sr, 0)) {
    abort_mission("wheels stuck on the arc");
    return false;
  }
  v += (v >= 0 ? seg.boost : -seg.boost);

  float corr = 0.0f;
  if (g.valid)
    corr = -KG_GRAY * (r_filt - r_target);
  float corr_max = fminf(GRAY_CORR_MAX_M, GRAY_CORR_MAX_FRAC * rc);
  if (corr > corr_max)
    corr = corr_max;
  if (corr < -corr_max)
    corr = -corr_max;
  float rc_cmd = rc + corr;

  float s = 0.5f * (sl + sr);
  seg.th_ref += dir * (s - seg.s_prev) / rc_cmd;
  seg.s_prev = s;

  float k = dir * TRACK_M / (2.0f * rc_cmd);
  float diff = KP_HEADING * (seg.th_ref - th);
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
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static void start_mission(float target, float start) {
  if (target < R_TARGET_MIN_M || target > R_TARGET_MAX_M) {
    printf("[GRAY] target %.2f m out of range [%.2f, %.2f]\n", (double)target,
           (double)R_TARGET_MIN_M, (double)R_TARGET_MAX_M);
    return;
  }
  if (start <= 0.0f || start > target - 0.05f)
    start = START_R_DEFAULT_M;
  r_target = target;
  start_r = start;
  rc = sqrtf(r_target * r_target - SENSOR_AHEAD_M * SENSOR_AHEAD_M);
  float margin = asinf(fminf(EDGE_MARGIN_M / rc, 0.9f));
  float phi_max = rad(90.0f) - margin;
  sweep_out = fmaxf(phi_max - rad(START_ANGLE_DEG), 0.0f);
  sweep_back = fmaxf(phi_max - margin, 0.0f);
  swept_done = swept_now = 0.0f;
  r_filt = g.valid ? g.r_m : r_target;
  printf("[GRAY] START target r=%.3f m (start %.3f m, arc centre %.3f m) "
         "out %.1f deg, back %.1f deg\n",
         (double)r_target, (double)start_r, (double)rc, (double)deg(sweep_out),
         (double)deg(sweep_back));
  settling = false;
  yellow_led(true);
  enter(CS_SEEK);
}

static void start_calibration(float start) {
  start_r = (start > 0.0f && start < 0.5f) ? start : START_R_DEFAULT_M;
  cal_n = 0;
  cal_sum = 0.0f;
  cal_count = 0;
  cal_bin_end = start_r + CAL_STEP_M;
  printf("[GRAY] CALIBRATE from r=%.3f m to %.2f m along the diagonal\n",
         (double)start_r, (double)CAL_END_R_M);
  settling = false;
  yellow_led(true);
  enter(CS_CALIBRATE);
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

bool circle_handle_frame(const can_frame_t *f) {
  if (f->id != CAN_ID_GRAY_CMD || f->dlc < 2)
    return false;
  float r = f->dlc >= 4 ? get_u16(&f->data[2]) / 1000.0f : 0.0f;
  float r0 = f->dlc >= 6 ? get_u16(&f->data[4]) / 1000.0f : 0.0f;
  printf("[CMD] seq=%u cmd=%u r=%.3f r0=%.3f\n", f->data[0], f->data[1],
         (double)r, (double)r0);
  switch (f->data[1]) {
  case GRAY_CMD_START:
    start_mission(r, r0);
    break;
  case GRAY_CMD_STOP:
    circle_stop("user");
    break;
  case GRAY_CMD_CALIBRATE:
    start_calibration(r0);
    break;
  case GRAY_CMD_MUTE:
    muted = !muted;
    printf("[GRAY] buzzer %s\n", muted ? "muted" : "on");
    break;
  default:
    break;
  }
  return true;
}

// ---- Status ----------------------------------------------------------------
static void send_status(void) {
  float swept = swept_done + ((st == CS_ARC_OUT || st == CS_ARC_BACK) ? swept_now : 0.0f);
  int32_t r_mm = g.valid ? (int32_t)lroundf(g.r_m * 1000.0f) : 0;
  int32_t sw = (int32_t)lroundf(deg(swept) * 10.0f);
  uint8_t flags = (muted ? GRAY_FLAG_MUTED : 0) | (g.valid ? GRAY_FLAG_GRAY_VALID : 0);

  can_frame_t f = {.id = CAN_ID_GRAY_STATUS, .dlc = 8};
  f.data[0] = status_seq++;
  f.data[1] = (uint8_t)st;
  f.data[2] = (uint8_t)g.band;
  f.data[3] = flags;
  r_mm = clamp_i(r_mm, 0, 65535);
  f.data[4] = (uint8_t)(r_mm & 0xFF);
  f.data[5] = (uint8_t)(r_mm >> 8);
  sw = clamp_i(sw, -32768, 32767);
  f.data[6] = (uint8_t)((uint16_t)sw & 0xFF);
  f.data[7] = (uint8_t)((uint16_t)sw >> 8);
  mcp2515_send_message(&f);
}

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
  next_tick = next_status = next_print = get_absolute_time();
  last_gray_ok = get_absolute_time();
  finish_tone_until = get_absolute_time();
}

void circle_step(void) {
  if (!time_reached(next_tick))
    return;
  next_tick = make_timeout_time_ms(TICK_MS);

  if (reflect_update(&g)) {
    last_gray_ok = get_absolute_time();
    r_filt += R_FILTER_K * (g.r_m - r_filt);
  }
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
    if (time_reached(settle_until)) {
      settling = false;
      enter(after_settle);
    }
  } else {
    switch (st) {
    case CS_SEEK: {
      float d = rc - (start_r - SENSOR_AHEAD_M);
      if (step_straight(d, V_SEEK)) {
        printf("[GRAY] reached r=%.3f m by encoders, gray says %.3f m (band %d)\n",
               (double)r_target, (double)g.r_m, g.band);
        finish_segment(CS_TURN);
      }
      break;
    }
    case CS_TURN:
      if (step_pivot(rad(90.0f), +1))
        finish_segment(sweep_out > 0.0f ? CS_ARC_OUT : CS_ARC_BACK);
      break;
    case CS_ARC_OUT:
      if (step_arc(sweep_out, +1, V_ARC)) {
        swept_done += swept_now;
        swept_now = 0.0f;
        printf("[SEMI] far edge reached, %.1f deg swept\n", (double)deg(swept_done));
        finish_segment(CS_ARC_BACK);
      }
      break;
    case CS_PIVOT: // no longer used: the way back is driven in reverse
      finish_segment(CS_ARC_BACK);
      break;
    case CS_ARC_BACK:
      // Same circle, driven in reverse: no 180 deg turn whose error would
      // bend the whole way back.
      if (step_arc(sweep_back, +1, -V_ARC)) {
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

  if (time_reached(next_status)) {
    next_status = make_timeout_time_ms(STATUS_PERIOD_MS);
    send_status();
  }
  if (time_reached(next_print)) {
    next_print = make_timeout_time_ms(PRINT_PERIOD_MS);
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
}
