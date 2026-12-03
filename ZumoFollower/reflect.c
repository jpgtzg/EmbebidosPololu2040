// Reflectance sensors read by RC timing on GP22..GP18 (S1..S5, left to right),
// ported from ZumoReflectanceStage1/main.c. The Pololu PIO driver is not used
// because it saturates at ~128 us and the dark end of the terrain reads ~300 us.

#include "reflect.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "pico/stdlib.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define SENSOR_GPIO_MASK (0x1Fu << 18) // GP18..GP22
#define EMITTER_GPIO 26u
#define CHARGE_US 12u
#define LOW_CONFIRM_US 10u
// The terrain never reads above ~310 us; a short timeout keeps the loop fast.
#define TIMEOUT_US 1000u
#define FILTER_K 0.35f // low-pass weight of the newest reading

static const unsigned sensor_pins[REFLECT_SENSORS] = {22, 21, 20, 19, 18};

// Sensor positions along the row, S3 = 0 (QuickExperiment, section 1.1).
static const float sensor_s_m[REFLECT_SENSORS] = {-0.044f, -0.009f, 0.0f,
                                                  0.009f, 0.044f};

// Per-sensor medians over the light and dark samples (QuickExperiment, Table 1).
static const float t_light_us[REFLECT_SENSORS] = {70, 53, 36, 49, 66};
static const float t_dark_us[REFLECT_SENSORS] = {303, 191, 137, 160, 187};

// n -> radius table. PLACEHOLDER: only r = 1.00 m was measured (n ~ 0.07-0.22),
// so this is a straight line through (0, 0) and (0.15, 1.0). Run the
// calibration sweep (UI "Calibrar") and paste the printed table here.
static gray_cal_pt_t table[GRAY_TABLE_MAX] = {
    {0.00f, 0.00f},
    {0.15f, 1.00f},
    {0.33f, 2.20f},
};
static int table_n = 3;

static bool filter_primed = false;

void reflect_init(void) {
  for (unsigned i = 0; i < REFLECT_SENSORS; ++i) {
    gpio_init(sensor_pins[i]);
    gpio_disable_pulls(sensor_pins[i]);
    gpio_set_dir(sensor_pins[i], GPIO_IN);
  }
  gpio_init(EMITTER_GPIO);
  gpio_put(EMITTER_GPIO, 1);
  gpio_set_dir(EMITTER_GPIO, GPIO_OUT);
  sleep_ms(2);
}

// Returns the timeout mask (bit 0 = S1). Only the USB interrupt is masked during
// the timing window so the encoder interrupts keep counting.
static uint32_t read_reflectance_us(uint32_t readings[REFLECT_SENSORS]) {
  uint32_t first_low_us[REFLECT_SENSORS] = {0};
  uint32_t low_candidates = 0;
  uint32_t pending = (1u << REFLECT_SENSORS) - 1u;
  for (unsigned i = 0; i < REFLECT_SENSORS; ++i)
    readings[i] = TIMEOUT_US;

  gpio_put_masked(SENSOR_GPIO_MASK, SENSOR_GPIO_MASK);
  gpio_set_dir_out_masked(SENSOR_GPIO_MASK);
  busy_wait_us_32(CHARGE_US);

  bool usb_irq = irq_is_enabled(USBCTRL_IRQ);
  irq_set_enabled(USBCTRL_IRQ, false);
  const uint32_t start_us = time_us_32();
  gpio_set_dir_in_masked(SENSOR_GPIO_MASK);
  while (pending != 0u) {
    const uint32_t levels = gpio_get_all();
    const uint32_t elapsed_us = time_us_32() - start_us;
    if (elapsed_us >= TIMEOUT_US)
      break;
    for (unsigned i = 0; i < REFLECT_SENSORS; ++i) {
      const uint32_t bit = 1u << i;
      if (!(pending & bit))
        continue;
      if (levels & (1u << sensor_pins[i])) {
        low_candidates &= ~bit;
      } else if (!(low_candidates & bit)) {
        first_low_us[i] = elapsed_us;
        low_candidates |= bit;
      } else if (elapsed_us - first_low_us[i] >= LOW_CONFIRM_US) {
        readings[i] = first_low_us[i];
        pending &= ~bit;
      }
    }
  }
  irq_set_enabled(USBCTRL_IRQ, usb_irq);
  return pending;
}

static float radius_from_n(float n) {
  if (table_n < 2)
    return table_n == 1 ? table[0].r_m : 0.0f;
  // Extrapolate linearly beyond both ends so the controller still sees a slope.
  int i = 1;
  while (i < table_n - 1 && n > table[i].n)
    i++;
  float dn = table[i].n - table[i - 1].n;
  if (dn < 1e-6f)
    return table[i].r_m;
  float u = (n - table[i - 1].n) / dn;
  float r = table[i - 1].r_m + u * (table[i].r_m - table[i - 1].r_m);
  return r < 0.0f ? 0.0f : r;
}

// Least-squares fit of r_i^2 - s_i^2 = r^2 + 2 r sin(alpha) s_i
// (GrayLevel/alpha.c, alpha_from_radii).
static bool alpha_from_radii(const float r[], const bool use[], float *alpha_deg,
                             float *r3_m) {
  float ms = 0.0f, my = 0.0f, y[REFLECT_SENSORS];
  int k = 0;
  for (int i = 0; i < REFLECT_SENSORS; i++) {
    if (!use[i])
      continue;
    y[i] = r[i] * r[i] - sensor_s_m[i] * sensor_s_m[i];
    ms += sensor_s_m[i];
    my += y[i];
    k++;
  }
  if (k < 3)
    return false;
  ms /= k;
  my /= k;
  float sxx = 0.0f, sxy = 0.0f;
  for (int i = 0; i < REFLECT_SENSORS; i++) {
    if (!use[i])
      continue;
    sxx += (sensor_s_m[i] - ms) * (sensor_s_m[i] - ms);
    sxy += (sensor_s_m[i] - ms) * (y[i] - my);
  }
  if (sxx < 1e-12f)
    return false;
  float b = sxy / sxx;
  float a = my - b * ms;
  if (a <= 0.0f)
    return false;
  float r3 = sqrtf(a);
  float sa = b / (2.0f * r3);
  if (sa > 1.0f)
    sa = 1.0f;
  if (sa < -1.0f)
    sa = -1.0f;
  *alpha_deg = asinf(sa) * 57.2957795f;
  *r3_m = r3;
  return true;
}

static float median(float *v, int n) {
  for (int i = 1; i < n; i++) { // insertion sort, n <= 5
    float x = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > x) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = x;
  }
  return (n % 2) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

int gray_band_from_radius(float r_m) {
  int b = (int)(r_m / BAND_WIDTH_M);
  if (b < 0)
    b = 0;
  if (b > GRAY_BANDS - 1)
    b = GRAY_BANDS - 1;
  return b;
}

bool reflect_update(gray_state_t *g) {
  g->timeout_mask = read_reflectance_us(g->t_us);

  bool use[REFLECT_SENSORS];
  float r[REFLECT_SENSORS], rs[REFLECT_SENSORS];
  int k = 0;
  float n_sum = 0.0f;
  for (int i = 0; i < REFLECT_SENSORS; i++) {
    use[i] = !(g->timeout_mask & (1u << i));
    if (!use[i])
      continue;
    float t = (float)g->t_us[i];
    g->t_filt[i] = filter_primed ? g->t_filt[i] + FILTER_K * (t - g->t_filt[i]) : t;
    g->n[i] = (g->t_filt[i] - t_light_us[i]) / (t_dark_us[i] - t_light_us[i]);
    r[i] = radius_from_n(g->n[i]);
    rs[k++] = r[i];
    n_sum += g->n[i];
  }
  filter_primed = true;

  g->valid = k >= 3;
  if (!g->valid)
    return false;

  g->n_avg = n_sum / k;
  g->r_m = median(rs, k);
  float r3;
  g->fit_ok = alpha_from_radii(r, use, &g->alpha_deg, &r3);
  g->band = gray_band_from_radius(g->r_m);
  return true;
}

void gray_set_table(const gray_cal_pt_t *tab, int count) {
  if (count < 2)
    return;
  if (count > GRAY_TABLE_MAX)
    count = GRAY_TABLE_MAX;
  memcpy(table, tab, sizeof(gray_cal_pt_t) * (size_t)count);
  // Force n to increase so the table can be inverted.
  for (int i = 1; i < count; i++)
    if (table[i].n <= table[i - 1].n)
      table[i].n = table[i - 1].n + 1e-4f;
  table_n = count;
}

void gray_print_table(void) {
  printf("[CAL] gray table (paste into reflect.c):\n");
  for (int i = 0; i < table_n; i++)
    printf("    {%.4ff, %.3ff},\n", (double)table[i].n, (double)table[i].r_m);
}
