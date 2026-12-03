#include "goertzel.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define FS 8000
#define N 240            // 30 ms window, bin = Fs/N = 33.3 Hz
#define TONE_A_HZ 1000.0 // k = 30, 30 periods per window
#define TONE_B_HZ 1500.0 // k = 45, exactly 45 periods per window

#define ADC_PIN 26
#define CAPTURE_LEN 2048

#define CALIB_MS 2000
#define TONE_SNR_DB 10.0
#define DOMINANCE 4.0
#define REL_MIN 0.05
#define HOLD_BLOCKS 4 // 4 consecutive valid windows

#define CALIB_BLOCKS ((CALIB_MS * FS) / (N * 1000))
#define STATUS_EVERY 7

static uint16_t dma_buf[2][N];
static int dma_ch[2];

static volatile int ready_buf = -1;
static volatile uint32_t blocks_done = 0;
static volatile uint32_t overruns = 0;
static volatile uint64_t last_block_us = 0;

static void dma_irq_handler(void) {
  for (int i = 0; i < 2; i++) {
    if (dma_channel_get_irq0_status(dma_ch[i])) {
      dma_channel_acknowledge_irq0(dma_ch[i]);
      dma_channel_set_write_addr(dma_ch[i], dma_buf[i], false);
      if (ready_buf != -1)
        overruns++;
      ready_buf = i;
      blocks_done++;
      last_block_us = time_us_64();
    }
  }
}

static void acquisition_init(void) {
  adc_init();
  adc_gpio_init(ADC_PIN);
  adc_select_input(ADC_PIN - 26);

  adc_fifo_setup(true, true, 1, false, false);

  // this ensures that the ADC runs in sync with FS
  adc_set_clkdiv(48000000.0f / FS - 1.0f);

  dma_ch[0] = dma_claim_unused_channel(true);
  dma_ch[1] = dma_claim_unused_channel(true);

  for (int i = 0; i < 2; i++) {
    dma_channel_config c = dma_channel_get_default_config(dma_ch[i]);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    // when this channel finishes its N samples, it starts the other one
    // automatically so the ADC is never left without a buffer
    // and the CPU can process the full buffer meanwhile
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

int main() {
  stdio_init_all();
  sleep_ms(1500);

  goertzel_t gA, gB;
  goertzel_init(&gA, TONE_A_HZ, FS);
  goertzel_init(&gB, TONE_B_HZ, FS);

  printf("\nFs=%d Hz N=%d (bin %.1f Hz, window %.1f ms)\n", FS, N,
         (double)FS / N, 1000.0 * N / FS);
  printf("Tone A=%.0f Hz (k=%.2f)  Tone B=%.0f Hz (k=%.2f)\n", TONE_A_HZ,
         TONE_A_HZ * N / FS, TONE_B_HZ, TONE_B_HZ * N / FS);
  printf("Hold = %d windows (%.0f ms). Commands: 'c' FFT capture, 's' "
         "recalibrate silence, 'v' toggle status lines\n",
         HOLD_BLOCKS, 1000.0 * HOLD_BLOCKS * N / FS);
  acquisition_init();

  static uint16_t raw[N];
  static double x[N];
  static uint16_t capture[CAPTURE_LEN];
  bool capturing = false;
  bool verbose = false; // 'v' toggles the periodic status / Fs lines
  int cap_pos = 0;

  int calib_left = CALIB_BLOCKS;
  double cal_rms2 = 0, cal_pA = 0, cal_pB = 0;
  uint32_t cal_p2p_sum = 0, cal_p2p_max = 0;
  double floor_rms = 1.0, floor_pA = 1.0, floor_pB = 1.0;
  printf("Calibrating silence floor for %d ms - keep quiet...\n", CALIB_MS);

  int last_cand = 0, streak = 0, detected = 0;
  uint32_t status_count = 0;

  uint32_t fs_blocks0 = 0;
  uint64_t fs_t0 = 0;

  while (true) {
    int ch = getchar_timeout_us(0);
    if (ch == 'c' && !capturing) {
      capturing = true;
      cap_pos = 0;
    }
    if (ch == 'v')
      verbose = !verbose;
    if (ch == 's') {
      calib_left = CALIB_BLOCKS;
      cal_rms2 = cal_pA = cal_pB = 0;
      cal_p2p_sum = cal_p2p_max = 0;
      printf("Calibrating silence floor for %d ms - keep quiet...\n", CALIB_MS);
    }

    int b = take_ready_buffer();
    if (b < 0) {
      tight_loop_contents();
      continue;
    }
    memcpy(raw, dma_buf[b], sizeof raw);

    if (capturing) {
      int take = N;
      if (cap_pos + take > CAPTURE_LEN)
        take = CAPTURE_LEN - cap_pos;
      memcpy(&capture[cap_pos], raw, take * sizeof(uint16_t));
      cap_pos += take;
      if (cap_pos >= CAPTURE_LEN) {
        printf("BEGIN %d %d\n", FS, CAPTURE_LEN);
        for (int i = 0; i < CAPTURE_LEN; i++)
          printf("%u\n", capture[i]);
        printf("END\n");
        capturing = false;
        take_ready_buffer();
        continue;
      }
    }

    uint32_t t_start = time_us_32();

    // 1) Remove DC bias (mic output sits at ~Vcc/2 = ~2048 counts)
    uint32_t sum = 0;
    uint16_t vmin = 4095, vmax = 0;
    for (int i = 0; i < N; i++) {
      sum += raw[i];
      if (raw[i] < vmin)
        vmin = raw[i];
      if (raw[i] > vmax)
        vmax = raw[i];
    }
    const uint32_t p2p = vmax - vmin; // peak-to-peak amplitude (Max-Min)
    const double mean = (double)sum / N;
    double energy = 0.0;
    for (int i = 0; i < N; i++) {
      x[i] = (double)raw[i] - mean;
      energy += x[i] * x[i];
    }
    const double rms = sqrt(energy / N);

    // 2) Goertzel at the two command frequencies (states reset every window)
    const double pA = goertzel_power(&gA, x, N);
    const double pB = goertzel_power(&gB, x, N);
    const double relA = goertzel_relative(pA, energy, N);
    const double relB = goertzel_relative(pB, energy, N);

    // 2b) Silence calibration: average the floor over CALIB_MS
    if (calib_left > 0) {
      cal_rms2 += rms * rms;
      cal_pA += pA;
      cal_pB += pB;
      cal_p2p_sum += p2p;
      if (p2p > cal_p2p_max)
        cal_p2p_max = p2p;
      if (--calib_left == 0) {
        floor_rms = fmax(sqrt(cal_rms2 / CALIB_BLOCKS), 0.5);
        floor_pA = fmax(cal_pA / CALIB_BLOCKS, 1e-3);
        floor_pB = fmax(cal_pB / CALIB_BLOCKS, 1e-3);
        printf(
            "Silence floor: rms=%.2f  p2p avg=%lu max=%lu  PA=%.1f  PB=%.1f\n",
            floor_rms, (unsigned long)(cal_p2p_sum / CALIB_BLOCKS),
            (unsigned long)cal_p2p_max, floor_pA, floor_pB);
        printf("Thresholds: tone >= floor +%.0f dB, %.0fx dominance\n",
               TONE_SNR_DB, DOMINANCE);
        last_cand = streak = detected = 0;
      }
      continue;
    }

    // Estimated SNR of each tone vs. its own silence floor [dB]
    const double snrA = 10.0 * log10(pA / floor_pA + 1e-12);
    const double snrB = 10.0 * log10(pB / floor_pB + 1e-12);

    // 3) Decision: above the floor, dominant, unambiguous, long enough.
    // No overall-RMS gate: the per-tone SNR vs. the silence floor already
    // covers it, and broadband noise makes RMS barely move with a tone.
    int cand = 0;
    if (snrA >= TONE_SNR_DB && pA >= DOMINANCE * pB && relA >= REL_MIN)
      cand = 1;
    else if (snrB >= TONE_SNR_DB && pB >= DOMINANCE * pA && relB >= REL_MIN)
      cand = 2;
    if (cand != 0 && cand == last_cand)
      streak++;
    else
      streak = (cand != 0) ? 1 : 0;
    last_cand = cand;

    const int new_detected =
        (streak >= HOLD_BLOCKS) ? cand : (cand == 0 ? 0 : detected);
    const uint32_t proc_us = time_us_32() - t_start;

    if (new_detected != detected) {
      detected = new_detected;
      if (detected == 1)
        printf(">>> DETECTED: FIELD A (%.0f Hz)\n", TONE_A_HZ);
      else if (detected == 2)
        printf(">>> DETECTED: FIELD B (%.0f Hz)\n", TONE_B_HZ);
      else
        printf(">>> no command\n");
    }

    if (++status_count >= STATUS_EVERY) {
      status_count = 0;
      if (verbose)
        printf("p2p=%4lu rms=%6.1f  SNR_A=%5.1f dB SNR_B=%5.1f dB  relA=%.2f "
               "relB=%.2f%s  proc=%lu us\n",
               (unsigned long)p2p, rms, snrA, snrB, relA, relB,
               (vmin < 20 || vmax > 4075) ? " CLIPPING!" : "",
               (unsigned long)proc_us);
    }

    // 4) Every ~1 s report the measured sampling rate (proof for REQ-AUD-02)
    uint32_t nb;
    uint64_t tb;
    uint32_t irq = save_and_disable_interrupts();
    nb = blocks_done;
    tb = last_block_us;
    restore_interrupts(irq);
    if (fs_t0 == 0) {
      fs_t0 = tb;
      fs_blocks0 = nb;
    } else if (tb - fs_t0 >= 1000000) {
      const double fs_meas =
          (double)(nb - fs_blocks0) * N * 1e6 / (double)(tb - fs_t0);
      if (verbose)
        printf("[Fs measured = %.2f Hz, overruns = %lu]\n", fs_meas,
               (unsigned long)overruns);
      fs_t0 = tb;
      fs_blocks0 = nb;
    }
  }
}
