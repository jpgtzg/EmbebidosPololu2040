#include "detector.h"
#include "filters.h"
#include "goertzel.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include <string.h>

#define FS 8000
#define N 240
#define TONE_A_HZ 1000.0
#define TONE_B_HZ 1500.0

#define ADC_PIN 26
#define ADC_MID 2048

#define FIR_HALF_BW 75.0
#define IIR_BW 100.0

#define CALIB_MS 2000
#define TONE_SNR_DB 10.0
#define DOMINANCE 4.0
#define REL_MIN 0.30
#define HOLD_BLOCKS 4

#define CALIB_BLOCKS ((CALIB_MS * FS) / (N * 1000))

static uint16_t dma_buf[2][N];
static int dma_ch[2];

static volatile int ready_buf = -1;

static const bool use_fir = true;
static fir_t fir;
static biquad_t iirA, iirB;

static void dma_irq_handler(void) {
  for (int i = 0; i < 2; i++) {
    if (dma_channel_get_irq0_status(dma_ch[i])) {
      dma_channel_acknowledge_irq0(dma_ch[i]);
      dma_channel_set_write_addr(dma_ch[i], dma_buf[i], false);
      ready_buf = i;
    }
  }
}

static void acquisition_init(void) {
  adc_init();
  adc_gpio_init(ADC_PIN);
  adc_select_input(ADC_PIN - 26);

  adc_fifo_setup(true, true, 1, false, false);

  adc_set_clkdiv(48000000.0f / FS - 1.0f);

  dma_ch[0] = dma_claim_unused_channel(true);
  dma_ch[1] = dma_claim_unused_channel(true);

  for (int i = 0; i < 2; i++) {
    dma_channel_config c = dma_channel_get_default_config(dma_ch[i]);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    channel_config_set_chain_to(&c, dma_ch[1 - i]);
    dma_channel_configure(dma_ch[i], &c, dma_buf[i], &adc_hw->fifo, N, false);
    dma_channel_set_irq0_enabled(dma_ch[i], true);
  }
  irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
  irq_set_enabled(DMA_IRQ_0, true);

  adc_fifo_drain();
  dma_channel_start(dma_ch[0]);
  adc_run(true);
}

static int take_ready_buffer(void) {
  uint32_t irq = save_and_disable_interrupts();
  int i = ready_buf;
  ready_buf = -1;
  restore_interrupts(irq);
  return i;
}

static void filter_init(void) {
  const double tones[2] = {TONE_A_HZ, TONE_B_HZ};
  fir_init(&fir, tones, 2, FIR_HALF_BW, FS);
  biquad_init(&iirA, TONE_A_HZ, IIR_BW, FS);
  biquad_init(&iirB, TONE_B_HZ, IIR_BW, FS);
}

static float filter_step(float x) {
  if (use_fir)
    return fir_step(&fir, x);
  return biquad_step(&iirA, x) + biquad_step(&iirB, x);
}

int main() {
  stdio_init_all();
  sleep_ms(1500);

  goertzel_t gA, gB;
  goertzel_init(&gA, TONE_A_HZ, FS);
  goertzel_init(&gB, TONE_B_HZ, FS);

  detector_t det;
  detector_init(&det, TONE_SNR_DB, DOMINANCE, REL_MIN, HOLD_BLOCKS);

  filter_init();
  acquisition_init();

  static uint16_t raw[N];
  static double y[N];

  int calib_left = CALIB_BLOCKS;
  int detected = 0;
  printf("Calibrating silence floor for %d ms - keep quiet...\n", CALIB_MS);

  while (true) {
    int b = take_ready_buffer();
    if (b < 0) {
      tight_loop_contents();
      continue;
    }
    memcpy(raw, dma_buf[b], sizeof raw);

    double energy = 0.0;
    for (int i = 0; i < N; i++) {
      y[i] = filter_step((float)(raw[i] - ADC_MID));
      energy += y[i] * y[i];
    }

    const double pA = goertzel_power(&gA, y, N);
    const double pB = goertzel_power(&gB, y, N);

    if (calib_left > 0) {
      detector_calib_add(&det, pA, pB);
      if (--calib_left == 0) {
        detector_calib_finish(&det, CALIB_BLOCKS);
        printf("Listening.\n");
      }
      continue;
    }

    const int new_detected =
        detector_step(&det, pA, pB, goertzel_relative(pA, energy, N),
                      goertzel_relative(pB, energy, N));

    if (new_detected != detected) {
      detected = new_detected;
      if (detected == 1)
        printf(">>> DETECTED: FIELD A (%.0f Hz)\n", TONE_A_HZ);
      else if (detected == 2)
        printf(">>> DETECTED: FIELD B (%.0f Hz)\n", TONE_B_HZ);
      else
        printf(">>> no command\n");
    }
  }
}
