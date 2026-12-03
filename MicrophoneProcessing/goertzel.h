// Written by Juan Pablo Gutierrez
#pragma once

typedef struct {
  double f0;
  double coeff;
} goertzel_t;

void goertzel_init(goertzel_t *g, double f0, double fs);

float goertzel_power(const goertzel_t *g, const double *x, int n);

float goertzel_relative(double power, double energy, int n);
