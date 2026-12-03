#include "buzzer.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "reflect.h"

#define BUZZER_PIN 7
#define DUTY_PERCENT 10 // quieter than 50 % and still clearly audible

static uint slice;
static uint chan;
static uint32_t current_hz = 0;

// One note per band, darker = lower: C6, A5, F5, D5, A#4, G4.
static const uint32_t band_hz[GRAY_BANDS] = {1047, 880, 698, 587, 466, 392};

void buzzer_init(void) {
  gpio_set_function(BUZZER_PIN, GPIO_FUNC_PWM);
  slice = pwm_gpio_to_slice_num(BUZZER_PIN);
  chan = pwm_gpio_to_channel(BUZZER_PIN);
  pwm_set_enabled(slice, false);
  pwm_set_chan_level(slice, chan, 0);
}

void buzzer_tone(uint32_t hz) {
  if (hz == current_hz)
    return;
  current_hz = hz;
  if (hz == 0) {
    pwm_set_chan_level(slice, chan, 0);
    pwm_set_enabled(slice, false);
    return;
  }
  uint32_t sys = clock_get_hz(clk_sys);
  uint32_t div = sys / (hz * 65536u) + 1u; // integer divider so wrap fits 16 bits
  if (div > 255u)
    div = 255u;
  uint32_t wrap = sys / (div * hz) - 1u;
  pwm_set_clkdiv_int_frac(slice, (uint8_t)div, 0);
  pwm_set_wrap(slice, (uint16_t)wrap);
  pwm_set_chan_level(slice, chan, (uint16_t)(wrap * DUTY_PERCENT / 100u));
  pwm_set_enabled(slice, true);
}

void buzzer_off(void) { buzzer_tone(0); }

uint32_t buzzer_band_hz(int band) {
  if (band < 0)
    band = 0;
  if (band >= GRAY_BANDS)
    band = GRAY_BANDS - 1;
  return band_hz[band];
}
