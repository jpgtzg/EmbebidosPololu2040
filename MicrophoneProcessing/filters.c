#include "filters.h"
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846

static double ideal_lowpass(double fc, double fs, double m) {
  if (m == 0.0)
    return 2.0 * fc / fs;
  return sin(2.0 * PI * fc / fs * m) / (PI * m);
}

void fir_init(fir_t *f, const double *tones, int n_tones, double half_bw,
              double fs) {
  memset(f, 0, sizeof *f);

  for (int n = 0; n <= FIR_M; n++) {
    const double m = n - FIR_M / 2.0;

    double ideal = 0.0;
    for (int k = 0; k < n_tones; k++)
      ideal += ideal_lowpass(tones[k] + half_bw, fs, m) -
               ideal_lowpass(tones[k] - half_bw, fs, m);

    const double w = 0.54 - 0.46 * cos(2.0 * PI * n / FIR_M);
    f->h[n] = (float)(ideal * w);
  }
}

float fir_step(fir_t *f, float x) {
  f->x[f->pos] = x;

  float y = 0.0f;
  int i = f->pos;
  for (int k = 0; k < FIR_TAPS; k++) {
    y += f->h[k] * f->x[i];
    if (--i < 0)
      i = FIR_TAPS - 1;
  }

  if (++f->pos >= FIR_TAPS)
    f->pos = 0;
  return y;
}

void biquad_init(biquad_t *q, double f0, double bw, double fs) {
  memset(q, 0, sizeof *q);

  const double K = 2.0 * fs;
  const double W0 = K * tan(PI * f0 / fs);
  const double W1 = K * tan(PI * (f0 - bw / 2.0) / fs);
  const double W2 = K * tan(PI * (f0 + bw / 2.0) / fs);
  const double B = W2 - W1;

  const double a0 = K * K + B * K + W0 * W0;
  q->b0 = (float)(B * K / a0);
  q->b1 = 0.0f;
  q->b2 = (float)(-B * K / a0);
  q->a1 = (float)(2.0 * (W0 * W0 - K * K) / a0);
  q->a2 = (float)((K * K - B * K + W0 * W0) / a0);
}

float biquad_step(biquad_t *q, float x) {
  const int n0 = q->pos;
  const int n1 = (n0 + 2) % 3;
  const int n2 = (n0 + 1) % 3;

  q->w[n0] = x - q->a1 * q->w[n1] - q->a2 * q->w[n2];
  const float y = q->b0 * q->w[n0] + q->b1 * q->w[n1] + q->b2 * q->w[n2];

  q->pos = n2;
  return y;
}
