// Written by Juan Pablo Gutierrez
#pragma once

typedef struct {
  double f0;
  double coeff;
} goertzel_t;

// precomputes the coefficient for one tone
void goertzel_init(goertzel_t *g, double f0, double fs);

// runs the resonator over one block of n samples and returns the
// power of that single DFT bin
float goertzel_power(const goertzel_t *g, const double *x, int n);

// fraction of the block's energy that sits at the tone, if = 1 then it is apure
// tone exactly on the bin
float goertzel_relative(double power, double energy, int n);