#include "detector.h"
#include <math.h>
#include <string.h>

void detector_init(detector_t *d, double snr_db, double dominance,
                   double rel_min, int hold) {
  memset(d, 0, sizeof *d);
  d->snr_db = snr_db;
  d->dominance = dominance;
  d->rel_min = rel_min;
  d->hold = hold;
  d->floor_pA = d->floor_pB = 1.0;
}

void detector_calib_add(detector_t *d, double pA, double pB) {
  d->cal_pA += pA;
  d->cal_pB += pB;
}

void detector_calib_finish(detector_t *d, int blocks) {
  d->floor_pA = fmax(d->cal_pA / blocks, 1e-3);
  d->floor_pB = fmax(d->cal_pB / blocks, 1e-3);
  d->last_cand = d->streak = d->detected = 0;
}

int detector_step(detector_t *d, double pA, double pB, double relA,
                  double relB) {
  const double snrA = 10.0 * log10(pA / d->floor_pA + 1e-12);
  const double snrB = 10.0 * log10(pB / d->floor_pB + 1e-12);

  int cand = 0;
  if (snrA >= d->snr_db && pA >= d->dominance * pB && relA >= d->rel_min)
    cand = 1;
  else if (snrB >= d->snr_db && pB >= d->dominance * pA && relB >= d->rel_min)
    cand = 2;

  if (cand != 0 && cand == d->last_cand)
    d->streak++;
  else
    d->streak = (cand != 0) ? 1 : 0;
  d->last_cand = cand;

  if (d->streak >= d->hold)
    d->detected = cand;
  else if (cand == 0)
    d->detected = 0;
  return d->detected;
}
