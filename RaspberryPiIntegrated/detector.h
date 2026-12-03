#pragma once

typedef struct {
  double snr_db;
  double dominance;
  double rel_min;
  int hold;

  double floor_pA, floor_pB;
  double cal_pA, cal_pB;

  int last_cand, streak;
  int detected;
} detector_t;

void detector_init(detector_t *d, double snr_db, double dominance,
                   double rel_min, int hold);

void detector_calib_add(detector_t *d, double pA, double pB);
void detector_calib_finish(detector_t *d, int blocks);

int detector_step(detector_t *d, double pA, double pB, double relA,
                  double relB);
