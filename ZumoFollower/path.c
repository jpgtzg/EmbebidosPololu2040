#include "path.h"
#include <math.h>
#include <string.h>

#define D2R 0.01745329252f
#define R2D 57.2957795f

static float wrap180(float a) {
  while (a > 180.0f)
    a -= 360.0f;
  while (a <= -180.0f)
    a += 360.0f;
  return a;
}

static void add(path_t *P, float x, float y) {
  if (P->n < PATH_MAX_POINTS) {
    P->p[P->n].x = x;
    P->p[P->n].y = y;
    P->n++;
  }
}

static void begin(path_t *P) {
  P->n = 0;
  P->wp_n = 0;
  P->wp_next = 0;
  for (int k = 0; k < WP_COUNT; k++) {
    P->wp_vertex[k] = -1;
    P->wp_state[k] = 0;
    P->wp_dist[k] = 0.0f;
  }
}

static void mark(path_t *P, int idx) {
  P->wp_vertex[idx] = P->n - 1;
  P->wp_seq[P->wp_n++] = idx;
}

static void add_arc(path_t *P, float cx, float cy, float r, float a0,
                    float sweep) {
  int steps = (int)ceilf(fabsf(sweep) / ARC_STEP_DEG);
  for (int k = 1; k < steps; k++) {
    float a = (a0 + sweep * k / steps) * D2R;
    add(P, cx + r * cosf(a), cy + r * sinf(a));
  }
}

// Turn from entry E to exit X as a cubic Hermite curve that honors both
// recorded headings. The tangent
// length is the one that makes a cubic best approximate a circular arc of the
// turn angle, so an exact U-turn or 90 degree corner comes out as a circle.
// Interior points of the cubic Hermite curve from waypoint E to waypoint X.
static void add_hermite_interior(path_t *P, const waypoint_t *E,
                                 const waypoint_t *X) {
  float cx = X->x_cm - E->x_cm, cy = X->y_cm - E->y_cm;
  float chord = hypotf(cx, cy);
  if (chord < 2.0f)
    return;

  float hx = cosf(E->theta_deg * D2R), hy = sinf(E->theta_deg * D2R);
  float kx = cosf(X->theta_deg * D2R), ky = sinf(X->theta_deg * D2R);

  // turn angle; near 180 degrees the side of the chord decides left or right
  float turn = wrap180(X->theta_deg - E->theta_deg);
  if (fabsf(turn) > 150.0f) {
    float side = hx * cy - hy * cx;
    turn = side >= 0.0f ? fabsf(turn) : -fabsf(turn);
  }
  float phi = fabsf(turn) * D2R;
  float m = chord;
  if (phi > 0.05f)
    m = 2.0f * tanf(phi * 0.25f) / sinf(phi * 0.5f) * chord;

  int steps = (int)ceilf(fmaxf(fabsf(turn), 10.0f) / ARC_STEP_DEG);
  for (int k = 1; k < steps; k++) {
    float t = (float)k / (float)steps;
    float t2 = t * t, t3 = t2 * t;
    float h00 = 2.0f * t3 - 3.0f * t2 + 1.0f;
    float h10 = t3 - 2.0f * t2 + t;
    float h01 = -2.0f * t3 + 3.0f * t2;
    float h11 = t3 - t2;
    add(P, h00 * E->x_cm + h10 * m * hx + h01 * X->x_cm + h11 * m * kx,
        h00 * E->y_cm + h10 * m * hy + h01 * X->y_cm + h11 * m * ky);
  }
}

// Turn from entry E to exit X (cubic Hermite honoring both recorded headings).
// The tangent length is the one that makes a cubic best approximate a circular
// arc of the turn angle, so an exact U-turn or corner comes out as a circle.
static void add_turn_hermite(path_t *P, int ei, int xi) {
  add(P, WAYPOINTS[ei].x_cm, WAYPOINTS[ei].y_cm);
  mark(P, ei);
  add_hermite_interior(P, &WAYPOINTS[ei], &WAYPOINTS[xi]);
  add(P, WAYPOINTS[xi].x_cm, WAYPOINTS[xi].y_cm);
  mark(P, xi);
}

// U-turn recorded with a middle point (entry, apex, exit): two Hermite pieces
// that meet at the apex with its recorded heading.
static void add_turn_via(path_t *P, int ei, int mi, int xi) {
  add(P, WAYPOINTS[ei].x_cm, WAYPOINTS[ei].y_cm);
  mark(P, ei);
  add_hermite_interior(P, &WAYPOINTS[ei], &WAYPOINTS[mi]);
  add(P, WAYPOINTS[mi].x_cm, WAYPOINTS[mi].y_cm);
  mark(P, mi);
  add_hermite_interior(P, &WAYPOINTS[mi], &WAYPOINTS[xi]);
  add(P, WAYPOINTS[xi].x_cm, WAYPOINTS[xi].y_cm);
  mark(P, xi);
}

// 90 degree corner: instead of a curve through the recorded exit point, round
// the intersection V of the entry and exit heading lines with a fillet arc of
// radius C90_RADIUS_CM. The arc starts C90_RADIUS_CM*tan(turn/2) before V, so the
// robot starts turning before it reaches the corner. The exit waypoint is
// marked at the end of the arc.
static void add_corner_fillet(path_t *P, int ei, int xi) {
  const waypoint_t *E = &WAYPOINTS[ei], *X = &WAYPOINTS[xi];
  float hx = cosf(E->theta_deg * D2R), hy = sinf(E->theta_deg * D2R);
  float kx = cosf(X->theta_deg * D2R), ky = sinf(X->theta_deg * D2R);
  float cross = hx * ky - hy * kx;
  float dx = X->x_cm - E->x_cm, dy = X->y_cm - E->y_cm;
  float s = fabsf(cross) > 0.2f ? (dx * ky - dy * kx) / cross : -1.0f;
  float turn = wrap180(X->theta_deg - E->theta_deg);

  if (s < 1.0f || fabsf(turn) < 20.0f || fabsf(turn) > 160.0f) {
    add_turn_hermite(P, ei, xi);
    return;
  }

  float vx = E->x_cm + s * hx, vy = E->y_cm + s * hy;
  float half = 0.5f * fabsf(turn) * D2R;
  float r = C90_RADIUS_CM;
  float lead = r * tanf(half);
  if (lead > s - 0.5f) {
    lead = s - 0.5f;
    r = lead / tanf(half);
  }

  float t1x = vx - lead * hx, t1y = vy - lead * hy;
  float t2x = vx + lead * kx, t2y = vy + lead * ky;
  float nx = turn > 0.0f ? -hy : hy;
  float ny = turn > 0.0f ? hx : -hx;
  float ox = t1x + r * nx, oy = t1y + r * ny;
  float a0 = atan2f(t1y - oy, t1x - ox) * R2D;

  add(P, E->x_cm, E->y_cm);
  mark(P, ei);
  add(P, t1x, t1y);
  add_arc(P, ox, oy, r, a0, turn);
  add(P, t2x, t2y);
  mark(P, xi);
}

static void densify(path_t *P) {
  static pt_t coarse[PATH_MAX_POINTS];
  static int dense_of[PATH_MAX_POINTS];
  int cn = P->n;
  memcpy(coarse, P->p, (size_t)cn * sizeof(pt_t));
  P->n = 0;
  for (int i = 0; i < cn; i++) {
    dense_of[i] = P->n;
    add(P, coarse[i].x, coarse[i].y);
    if (i + 1 < cn) {
      float dx = coarse[i + 1].x - coarse[i].x;
      float dy = coarse[i + 1].y - coarse[i].y;
      int steps = (int)ceilf(hypotf(dx, dy) / TRAJ_STEP_CM);
      for (int k = 1; k < steps; k++) {
        float f = (float)k / (float)steps;
        add(P, coarse[i].x + dx * f, coarse[i].y + dy * f);
      }
    }
  }
  for (int k = 0; k < WP_COUNT; k++)
    if (P->wp_vertex[k] >= 0)
      P->wp_vertex[k] = dense_of[P->wp_vertex[k]];
}

static void finalize(path_t *P, float finish_cm) {
  densify(P);

  P->idx = 0;
  P->done = false;
  P->finish_cm = finish_cm;
  P->v_cmd = START_SPEED;
  P->pid_i = 0.0f;
  P->last_k = 0.0f;

  for (int i = 0; i + 1 < P->n; i++)
    P->hdg[i] =
        atan2f(P->p[i + 1].y - P->p[i].y, P->p[i + 1].x - P->p[i].x) * R2D;
  P->hdg[P->n - 1] = P->n > 1 ? P->hdg[P->n - 2] : 0.0f;

  // turning rate (rad/cm) over a short window, only used for the speed profile
  for (int i = 0; i < P->n; i++) {
    int j = i + 3 < P->n - 1 ? i + 3 : P->n - 1;
    float dist = hypotf(P->p[j].x - P->p[i].x, P->p[j].y - P->p[i].y);
    float dh = wrap180(P->hdg[j] - P->hdg[i]);
    P->kappa[i] = dist > 1e-3f ? fabsf(dh * D2R) / dist : 0.0f;
  }
}

// Builds the lap from waypoint `from` back to P1. With `reverse` the lap always
// starts at P1 and is driven in the opposite direction: the points and the
// waypoint bookkeeping are flipped before finalize, which then recomputes the
// headings for travel the other way.
static void build_route(path_t *P, int from, bool reverse) {
  begin(P);
  int i = from;
  while (i < WP_COUNT) {
    const waypoint_t *w = &WAYPOINTS[i];
    if (i + 2 < WP_COUNT && w->kind == WP_U_ENTRY &&
        WAYPOINTS[i + 1].kind == WP_U_MID &&
        WAYPOINTS[i + 2].kind == WP_U_EXIT) {
      add_turn_via(P, i, i + 1, i + 2);
      i += 3;
      continue;
    }
    if (i + 1 < WP_COUNT) {
      const waypoint_t *nx = &WAYPOINTS[i + 1];
      bool u = w->kind == WP_U_ENTRY && nx->kind == WP_U_EXIT;
      bool c90 = w->kind == WP_C90_ENTRY && nx->kind == WP_C90_EXIT;
      if (u || c90) {
        if (c90)
          add_corner_fillet(P, i, i + 1);
        else
          add_turn_hermite(P, i, i + 1);
        i += 2;
        continue;
      }
    }
    add(P, w->x_cm, w->y_cm);
    mark(P, i);
    i++;
  }
  add(P, WAYPOINTS[WP_FINAL_IDX].x_cm, WAYPOINTS[WP_FINAL_IDX].y_cm);

  if (reverse) {
    int last = P->n - 1;
    for (int a = 0, b = last; a < b; a++, b--) {
      pt_t t = P->p[a];
      P->p[a] = P->p[b];
      P->p[b] = t;
    }
    for (int k = 0; k < WP_COUNT; k++)
      if (P->wp_vertex[k] >= 0)
        P->wp_vertex[k] = last - P->wp_vertex[k];
    for (int a = 0, b = P->wp_n - 1; a < b; a++, b--) {
      int t = P->wp_seq[a];
      P->wp_seq[a] = P->wp_seq[b];
      P->wp_seq[b] = t;
    }
  }
  finalize(P, FINISH_RADIUS_CM);

  // the robot starts on the first waypoint of a forward lap: already reached
  if (!reverse && P->wp_n > 0) {
    P->wp_state[P->wp_seq[0]] = 1;
    P->wp_next = 1;
  }
}

void path_build_from(path_t *P, int from) { build_route(P, from, false); }

void path_build_reverse(path_t *P) { build_route(P, 0, true); }

float path_trim_to_pose(path_t *P, const pose_t *pose) {
  // the last points coincide with the start (P1): search before them only
  int last = P->n - 1 - FINAL_REGION_PTS;
  if (last < 0)
    last = 0;
  int best = 0;
  float best_d = 1e9f;
  for (int i = 0; i <= last; i++) {
    float d = hypotf(P->p[i].x - pose->x_cm, P->p[i].y - pose->y_cm);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }

  if (best > 0) {
    int m = P->n - best;
    memmove(P->p, &P->p[best], (size_t)m * sizeof(pt_t));
    memmove(P->hdg, &P->hdg[best], (size_t)m * sizeof(float));
    memmove(P->kappa, &P->kappa[best], (size_t)m * sizeof(float));
    P->n = m;

    for (int k = 0; k < WP_COUNT; k++) {
      if (P->wp_vertex[k] >= 0) {
        P->wp_vertex[k] -= best;
        if (P->wp_vertex[k] < 0)
          P->wp_vertex[k] = -1;
      }
    }
    int w = 0;
    for (int j = 0; j < P->wp_n; j++) {
      int k = P->wp_seq[j];
      if (P->wp_vertex[k] >= 0)
        P->wp_seq[w++] = k;
    }
    P->wp_n = w;
  }

  P->idx = 0;
  P->wp_next = 0;
  while (P->wp_next < P->wp_n && P->wp_state[P->wp_seq[P->wp_next]] == 1)
    P->wp_next++;
  return best_d;
}

void path_build_line(path_t *P, float x0, float y0, float x1, float y1) {
  begin(P);
  add(P, x0, y0);
  add(P, x1, y1);
  finalize(P, LINE_FINISH_CM);
}

int path_nearest_wp(const pose_t *pose, float *dist_cm) {
  int best = 0;
  float bd = 1e9f;
  for (int i = 0; i < WP_COUNT; i++) {
    float d =
        hypotf(WAYPOINTS[i].x_cm - pose->x_cm, WAYPOINTS[i].y_cm - pose->y_cm);
    if (d < bd) {
      bd = d;
      best = i;
    }
  }
  if (dist_cm)
    *dist_cm = bd;
  return best;
}

float path_start_heading_error(const path_t *P, const pose_t *pose) {
  if (P->n < 2)
    return 0.0f;
  return wrap180(P->hdg[0] - pose->theta_deg);
}

static int32_t clamp_speed(float v) {
  if (v > 6000.0f)
    return 6000;
  if (v < -6000.0f)
    return -6000;
  return (int32_t)lroundf(v);
}

static float seg_t(const path_t *P, int s, float px, float py) {
  float ax = P->p[s].x, ay = P->p[s].y, bx = P->p[s + 1].x, by = P->p[s + 1].y;
  float dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
  if (len2 < 1e-6f)
    return 1.0f;
  return ((px - ax) * dx + (py - ay) * dy) / len2;
}

void path_follow(path_t *P, const pose_t *raw_pose, float dt_s,
                 drive_cmd_t *out) {
  // The pose is POSE_LATENCY_MS old: advance it with the last command.
  float lat = POSE_LATENCY_MS / 1000.0f;
  float v_cm_s = P->v_cmd * CM_S_PER_UNIT;
  float omega_deg_s = 2.0f * P->last_k * CM_S_PER_UNIT / TRACK_CM * R2D;
  pose_t pred = *raw_pose;
  pred.theta_deg = wrap180(raw_pose->theta_deg + omega_deg_s * lat * 0.5f);
  pred.x_cm += v_cm_s * lat * cosf(pred.theta_deg * D2R);
  pred.y_cm += v_cm_s * lat * sinf(pred.theta_deg * D2R);
  pred.theta_deg = wrap180(raw_pose->theta_deg + omega_deg_s * lat);
  const pose_t *pose = &pred;

  float px = pose->x_cm, py = pose->y_cm;
  const pt_t *end = &P->p[P->n - 1];
  out->dist_end_cm = hypotf(end->x - px, end->y - py);

  while (P->idx < P->n - 2 && seg_t(P, P->idx, px, py) >= 1.0f)
    P->idx++;

  float t = seg_t(P, P->idx, px, py);
  if (t < 0.0f)
    t = 0.0f;
  if (t > 1.0f)
    t = 1.0f;
  const pt_t *a = &P->p[P->idx], *b = &P->p[P->idx + 1];
  pt_t cur = {a->x + t * (b->x - a->x), a->y + t * (b->y - a->y)};

  // signed cross-track error: positive when the robot is left of the line
  float tx = cosf(P->hdg[P->idx] * D2R), ty = sinf(P->hdg[P->idx] * D2R);
  float side = tx * (py - a->y) - ty * (px - a->x);
  float e_ct = copysignf(hypotf(px - cur.x, py - cur.y), side);
  out->xtrack_cm = fabsf(e_ct);
  out->xtrack_signed_cm = e_ct;

  out->wp_new_reached = 0;
  out->wp_new_missed = 0;
  while (P->wp_next < P->wp_n) {
    int k = P->wp_seq[P->wp_next];
    float d = hypotf(WAYPOINTS[k].x_cm - px, WAYPOINTS[k].y_cm - py);
    if (d <= WP_REACH_CM) {
      P->wp_state[k] = 1;
      P->wp_dist[k] = d;
      out->wp_new_reached |= (uint32_t)(1u << k);
    } else if (P->idx > P->wp_vertex[k]) {
      P->wp_state[k] = -1;
      out->wp_new_missed |= (uint32_t)(1u << k);
    } else {
      break;
    }
    P->wp_next++;
  }

  bool final_region = P->idx >= P->n - FINAL_REGION_PTS;
  bool past_end = P->idx == P->n - 2 && seg_t(P, P->idx, px, py) >= 1.0f;
  if (final_region && (out->dist_end_cm < P->finish_cm || past_end))
    P->done = true;
  if (P->done) {
    out->left = out->right = 0;
    out->err_deg = 0;
    out->speed = 0;
    out->pid_p = out->pid_i = out->pid_d = 0;
    return;
  }

  // heading reference: tangent of the trajectory a short distance ahead
  int ti = P->idx + LOOKAHEAD_PTS;
  if (ti > P->n - 2)
    ti = P->n - 2;
  float e_h = wrap180(P->hdg[ti] - pose->theta_deg);

  // speed profile: CURVE_SPEED if a curve is within BRAKE_DIST_CM ahead, up to
  // STRAIGHT_SPEED on straights
  float kmax = 0.0f, walked = 0.0f;
  for (int i = P->idx; i < P->n - 1 && walked < BRAKE_DIST_CM; i++) {
    if (P->kappa[i] > kmax)
      kmax = P->kappa[i];
    walked += hypotf(P->p[i + 1].x - P->p[i].x, P->p[i + 1].y - P->p[i].y);
  }
  float f = 1.0f - kmax / KAPPA_REF;
  if (f < 0.0f)
    f = 0.0f;
  if (f > 1.0f)
    f = 1.0f;
  float vc = CURVE_SPEED;
  float v = vc + (STRAIGHT_SPEED - vc) * f;

  // large heading errors (off the line, start of a run) still slow it down
  float ae = fabsf(e_h);
  if (ae > TURN_SLOW_START_DEG) {
    float s = (ae - TURN_SLOW_START_DEG) / (TURN_SLOW_DEG - TURN_SLOW_START_DEG);
    v *= 1.0f - 0.5f * (s > 1.0f ? 1.0f : s);
  }

  if (v > P->v_cmd + ACCEL_STEP)
    v = P->v_cmd + ACCEL_STEP;
  P->v_cmd = v;

  // PID on the cross-track error
  float dt = dt_s;
  if (dt < 0.005f)
    dt = 0.005f;
  if (dt > 0.2f)
    dt = 0.2f;

  // D term: lateral velocity from the heading relative to the line, which is
  // smoother and has no lag compared to differentiating the position.
  float e_line = wrap180(pose->theta_deg - P->hdg[P->idx]);
  float lateral_vel = sinf(e_line * D2R) * v * CM_S_PER_UNIT;

  // I term: only integrates on straights near the line; decays in curves
  bool straight = fabsf(wrap180(P->hdg[ti] - P->hdg[P->idx])) < PID_I_STRAIGHT_DEG;
  if (straight && v > 1.0f && fabsf(e_ct) < PID_I_ACTIVE_CM) {
    P->pid_i += e_ct * dt;
    float imax = PID_I_TERM_MAX / KI_CT;
    if (P->pid_i > imax)
      P->pid_i = imax;
    if (P->pid_i < -imax)
      P->pid_i = -imax;
  } else if (!straight) {
    P->pid_i -= P->pid_i * dt / PID_I_DECAY_S;
  }

  out->pid_p = KP_CT * e_ct;
  out->pid_i = KI_CT * P->pid_i;
  out->pid_d = KD_CT * lateral_vel;

  // k > 0 turns left; a robot left of the line (e_ct > 0) must turn right
  float k = KH_HEAD * e_h - (out->pid_p + out->pid_i + out->pid_d);
  P->last_k = k;
  out->left = clamp_speed(v - k);
  out->right = clamp_speed(v + k);
  out->err_deg = e_h;
  out->speed = v;
}
