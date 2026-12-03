// Gray-level sensing with the five down-facing reflectance sensors.
//
// Field model (QuickExperimentReflectanceSensors): 1.5 m x 1.5 m gray terrain
// that gets darker with the distance (radius) to its white corner. Each reading
// is an RC discharge time in microseconds (longer = darker).
//
// Pipeline per reading:
//   t_i (us) -> n_i = (t_i - t_light_i) / (t_dark_i - t_light_i)   (per-sensor gain)
//            -> r_i = f(n_i)          (calibration table, linear interpolation)
//            -> r   = median(r_i)     (robust radius of the row)
//            -> band = floor(r / BAND_WIDTH_M)
// plus the least-squares fit r_i^2 - s_i^2 = r^2 + 2 r sin(alpha) s_i (alpha).

#ifndef REFLECT_H
#define REFLECT_H

#include <stdbool.h>
#include <stdint.h>

#define REFLECT_SENSORS 5
#define GRAY_BANDS 6
#define BAND_WIDTH_M 0.25f // 6 bands x 25 cm cover radii 0 .. 1.5 m
#define GRAY_TABLE_MAX 40

// One calibration point: normalized gray n (0 = light, 1 = dark) at radius r.
typedef struct {
  float n;
  float r_m;
} gray_cal_pt_t;

typedef struct {
  uint32_t t_us[REFLECT_SENSORS]; // last raw discharge times
  uint32_t timeout_mask;          // bit i set: sensor i timed out
  float t_filt[REFLECT_SENSORS];  // low-pass filtered times
  float n[REFLECT_SENSORS];       // normalized gray per sensor
  float n_avg;                    // mean normalized gray of the valid sensors
  float r_m;                      // radius estimate (median of r_i)
  float alpha_deg;                // row vs. tangent angle (only if fit_ok)
  bool fit_ok;
  int band;                       // 0 = lightest .. GRAY_BANDS-1 = darkest
  bool valid;                     // at least 3 sensors without timeout
} gray_state_t;

void reflect_init(void);

// Reads the sensors once (~0.1-0.5 ms) and updates g. Returns g->valid.
bool reflect_update(gray_state_t *g);

// Replaces the n -> r table (e.g. after a calibration sweep). n must increase.
void gray_set_table(const gray_cal_pt_t *tab, int count);
void gray_print_table(void);

int gray_band_from_radius(float r_m);

#endif // REFLECT_H
