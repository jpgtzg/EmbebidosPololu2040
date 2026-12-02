// Zumo 2040 buzzer on GP7, driven by PWM.

#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>

void buzzer_init(void);
void buzzer_tone(uint32_t hz); // 0 = silence; same frequency again is a no-op
void buzzer_off(void);

// Note for a gray band: band 0 (lightest) is the highest pitch.
uint32_t buzzer_band_hz(int band);

#endif // BUZZER_H
