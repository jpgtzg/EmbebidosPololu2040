#include "homing.h"
#include "motors.h"
#include "pico/stdlib.h"
#include "pose.h"
#include <math.h>
#include <stdio.h>

#define R2D 57.2957795f

// "Already there": within these, nothing moves. The position limits are loose on
// purpose: the camera marker is not exactly on the turning centre, so turning
// moves it, and a tight limit makes the robot chase it in circles.
#define POS_TOL_CM 8.0f
#define HEAD_TOL_DEG 6.0f
// accepted after the final turn
#define FINAL_TOL_CM 11.0f
#define MAX_RETRIES 3

#define CAMERA_SETTLE_MS 1000 // pose must be seen this long before moving
#define TIMEOUT_MS 30000
#define PAUSE_MS 450 // let the camera catch up after stopping

#define TURN_FAST 1500
#define TURN_SLOW 1300
#define TURN_FINE_DEG 50.0f // below this, turn in short pulses
#define DRIVE_MIN 900
#define DRIVE_MAX 2200
#define DRIVE_PER_CM 60.0f
#define STEER_PER_DEG 25.0f
#define STEER_MAX 1600.0f
// target more behind than this: drive backwards (with some hysteresis)
#define REVERSE_DEG 100.0f
#define FORWARD_DEG 80.0f

typedef enum { PH_CHECK, PH_DRIVE, PH_ALIGN, PH_VERIFY } phase_t;

static pose_t target;
static phase_t phase;
static int retries;
static bool seen, moving, backwards;
static absolute_time_t seen_since, move_start, pause_until, pulse_end;
static bool pulsing;
static const char *status = "idle";

static float wrap180(float a) {
  while (a > 180.0f)
    a -= 360.0f;
  while (a <= -180.0f)
    a += 360.0f;
  return a;
}

// One control step toward the target, steering while moving. bearing is where
// the target is relative to the heading (positive = left).
static void drive(float dist, float bearing) {
  if (fabsf(bearing) > REVERSE_DEG)
    backwards = true;
  else if (fabsf(bearing) < FORWARD_DEG)
    backwards = false;
  // in reverse it is the rear that has to point at the target
  float err = backwards ? wrap180(bearing - 180.0f) : bearing;

  // slower the more it still has to turn, so the arc stays tight
  float v = fminf(DRIVE_MIN + DRIVE_PER_CM * dist, DRIVE_MAX);
  v *= fmaxf(cosf(err / R2D), 0.0f);
  if (backwards)
    v = -v;
  float k = fminf(fmaxf(STEER_PER_DEG * err, -STEER_MAX), STEER_MAX);
  motors_set_speeds((int32_t)(v - k), (int32_t)(v + k));
}

static void stop_and_pause(void) {
  motors_set_speeds(0, 0);
  pulsing = false;
  pause_until = make_timeout_time_ms(PAUSE_MS);
}

// Turns in place toward err = 0 (positive = to the left). Small errors use a
// pulse followed by a pause, because the camera lags behind the robot.
static void turn(float err) {
  int dir = err > 0.0f ? 1 : -1;
  if (fabsf(err) > TURN_FINE_DEG) {
    motors_set_speeds(-dir * TURN_FAST, dir * TURN_FAST);
    return;
  }
  motors_set_speeds(-dir * TURN_SLOW, dir * TURN_SLOW);
  pulsing = true;
  pulse_end = make_timeout_time_ms(30 + (uint32_t)(2.0f * fabsf(err)));
}

void homing_begin(const pose_t *t) {
  target = *t;
  phase = PH_CHECK;
  retries = 0;
  seen = moving = pulsing = backwards = false;
  pause_until = get_absolute_time();
  status = "no camera pose";
}

const char *homing_status(void) { return status; }

homing_result_t homing_step(bool fresh, const pose_t *pose) {
  if (moving && absolute_time_diff_us(move_start, get_absolute_time()) >
                    (int64_t)TIMEOUT_MS * 1000) {
    motors_set_speeds(0, 0);
    printf("[HOME] gave up\n");
    return HOMING_FAILED;
  }
  if (pulsing && time_reached(pulse_end))
    stop_and_pause();
  if (!pose_usable()) {
    motors_set_speeds(0, 0);
    pulsing = seen = false;
    status = "no camera pose";
    return HOMING_BUSY;
  }
  if (!seen) {
    seen = true;
    seen_since = get_absolute_time();
  }
  if (!fresh || pulsing || !time_reached(pause_until))
    return HOMING_BUSY;

  float dx = target.x_cm - pose->x_cm, dy = target.y_cm - pose->y_cm;
  float dist = hypotf(dx, dy);
  float to_target = wrap180(atan2f(dy, dx) * R2D - pose->theta_deg);
  float to_heading = wrap180(target.theta_deg - pose->theta_deg);

  switch (phase) {
  case PH_CHECK:
    if (dist <= POS_TOL_CM && fabsf(to_heading) <= HEAD_TOL_DEG)
      return HOMING_ARRIVED;
    if (absolute_time_diff_us(seen_since, get_absolute_time()) <
        CAMERA_SETTLE_MS * 1000)
      break;
    printf("[HOME] driving to (%.1f, %.1f, %.1f), %.1f cm away\n",
           (double)target.x_cm, (double)target.y_cm, (double)target.theta_deg,
           (double)dist);
    moving = true;
    move_start = get_absolute_time();
    phase = dist > POS_TOL_CM ? PH_DRIVE : PH_ALIGN;
    break;

  case PH_DRIVE:
    status = "driving to the start point";
    // close enough, or just passed it
    if (dist <= POS_TOL_CM ||
        (dist < FINAL_TOL_CM &&
         fabsf(backwards ? wrap180(to_target - 180.0f) : to_target) > 90.0f)) {
      stop_and_pause();
      phase = PH_ALIGN;
    } else {
      drive(dist, to_target);
    }
    break;

  case PH_ALIGN:
    status = "aligning";
    if (fabsf(to_heading) <= HEAD_TOL_DEG) {
      stop_and_pause();
      phase = PH_VERIFY;
    } else {
      turn(to_heading);
    }
    break;

  case PH_VERIFY:
    if (fabsf(to_heading) > HEAD_TOL_DEG) {
      phase = PH_ALIGN;
    } else if (dist > FINAL_TOL_CM && retries < MAX_RETRIES) {
      retries++;
      phase = PH_DRIVE;
    } else if (dist > FINAL_TOL_CM) {
      printf("[HOME] gave up %.1f cm from the start point\n", (double)dist);
      return HOMING_FAILED;
    } else {
      printf("[HOME] arrived (%.1f cm, %.1f deg off)\n", (double)dist,
             (double)to_heading);
      return HOMING_ARRIVED;
    }
    break;
  }
  return HOMING_BUSY;
}
