#pragma once

#define FIR_M 200
#define FIR_TAPS (FIR_M + 1)

typedef struct {
  float h[FIR_TAPS];
  float x[FIR_TAPS];
  int pos;
} fir_t;

void fir_init(fir_t *f, const double *tones, int n_tones, double half_bw,
              double fs);

float fir_step(fir_t *f, float x);

typedef struct {
  float b0, b1, b2, a1, a2;
  float w[3];
  int pos;
} biquad_t;

void biquad_init(biquad_t *q, double f0, double bw, double fs);

float biquad_step(biquad_t *q, float x);
