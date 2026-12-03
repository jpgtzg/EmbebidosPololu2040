#include "goertzel.h"
#include <math.h>

void goertzel_init(goertzel_t *g, double f0, double fs) {
  const float w = 2.0f * (float)M_PI * f0 / fs;
  g->f0 = f0;
  g->coeff = 2.0f * cosf(w);
}

float goertzel_power(const goertzel_t *g, const double *x, int n) {
  float s1 = 0.0f, s2 = 0.0f;

  for (int i = 0; i < n; i++) {
    const float s0 = x[i] + g->coeff * s1 - s2;
    s2 = s1;
    s1 = s0;
  }

  return s1 * s1 + s2 * s2 - g->coeff * s1 * s2;
}

float goertzel_relative(double power, double energy, int n) {
  if (energy <= 0.0f)
    return 0.0f;
  return 2.0f * power / ((float)n * energy);
}
