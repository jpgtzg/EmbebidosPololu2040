// Gray-circle mode: seek a target radius and trace the arc of constant gray.
// Uses the reflectance sensors, encoders and buzzer; no camera needed.

#ifndef CIRCLE_H
#define CIRCLE_H

#include <stdbool.h>

void circle_init(void);

// Drive out to radius r_m, then follow the arc that keeps the gray found there,
// ending at the edges of the square. The camera gives the starting radius; r0_m
// is used only without it (<= 0 uses the default).
void circle_start(float r_m, float r0_m);

// Calibration sweep along the diagonal (only affects the displayed radius).
void circle_calibrate(float r0_m);

void circle_stop(const char *why);
void circle_set_muted(bool mute);
void circle_step(void); // call every loop while in gray-circle mode
void circle_print_status(void);

#endif // CIRCLE_H
