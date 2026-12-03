// Tone detection: the microphone signal is filtered (FIR or IIR) around the two
// command frequencies and measured with Goertzel, with a silence calibration and
// a hold time so only a sustained tone counts as a command.

#include "tone.h"
#include "FreeRTOS.h"
#include "can_bus.h"
#include "detector.h"
#include "filters.h"
#include "goertzel.h"
#include "mic.h"
#include "pico/stdlib.h"
#include "task.h"
#include <math.h>
#include <stdio.h>

#define N MIC_BLOCK
#define TONE_A_HZ 1000.0 // k = 30, 30 periods per window
#define TONE_B_HZ 1500.0 // k = 45, exactly 45 periods per window

#define ADC_MID 2048     // mic output sits at ~Vcc/2
#define FIR_HALF_BW 75.0 // passband = tone +/- 75 Hz
#define IIR_BW 100.0     // bandwidth of each IIR bandpass

#define CALIB_MS 2000
#define TONE_SNR_DB 10.0
#define DOMINANCE 4.0
#define REL_MIN 0.30
#define HOLD_BLOCKS 4 // 4 consecutive valid windows

#define CALIB_BLOCKS ((CALIB_MS * MIC_FS) / (N * 1000))
#define SEND_TRIES 3

tone_status_t tone_status = {.calibrating = 1};

static const bool use_fir = true; // false = IIR bank
static fir_t fir;
static biquad_t iirA, iirB;

static void filter_init(void) {
  const double tones[2] = {TONE_A_HZ, TONE_B_HZ};
  fir_init(&fir, tones, 2, FIR_HALF_BW, MIC_FS);
  biquad_init(&iirA, TONE_A_HZ, IIR_BW, MIC_FS);
  biquad_init(&iirB, TONE_B_HZ, IIR_BW, MIC_FS);
}

static float filter_step(float x) {
  if (use_fir)
    return fir_step(&fir, x);
  return biquad_step(&iirA, x) + biquad_step(&iirB, x);
}

static bool send_tone(int tone) {
  static uint8_t seq = 0;
  can_frame_t frame = {.id = CAN_ID_TONE, .dlc = 2};
  frame.data[0] = seq++;
  frame.data[1] = (uint8_t)tone;

  for (int i = 0; i < SEND_TRIES; i++) {
    if (can_bus_send(&frame))
      return true;
  }
  printf("CAN tone TX failed\n");
  return false;
}

void tone_task(void *pvParameters) {
  (void)pvParameters;

  goertzel_t gA, gB;
  goertzel_init(&gA, TONE_A_HZ, MIC_FS);
  goertzel_init(&gB, TONE_B_HZ, MIC_FS);

  detector_t det;
  detector_init(&det, TONE_SNR_DB, DOMINANCE, REL_MIN, HOLD_BLOCKS);
  filter_init(); // before the DMA starts

  mic_init(xTaskGetCurrentTaskHandle());
  printf("Tone Task (Core %u): A=%.0f Hz, B=%.0f Hz, window %.1f ms\n",
         get_core_num(), TONE_A_HZ, TONE_B_HZ, 1000.0 * N / MIC_FS);
  printf("Calibrating silence floor for %d ms - keep quiet...\n", CALIB_MS);

  static uint16_t raw[N];
  static double x[N];

  int calib_left = CALIB_BLOCKS;
  int detected = 0;

  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (!mic_take_block(raw))
      continue;

    // 1) Microphone level for the web page (DC bias removed)
    uint32_t sum = 0;
    for (int i = 0; i < N; i++)
      sum += raw[i];
    const double mean = (double)sum / N;
    double energy = 0.0;
    uint16_t vmin = 4095, vmax = 0;
    for (int i = 0; i < N; i++) {
      x[i] = (double)raw[i] - mean;
      energy += x[i] * x[i];
      if (raw[i] < vmin)
        vmin = raw[i];
      if (raw[i] > vmax)
        vmax = raw[i];
    }
    tone_status.blocks++;
    tone_status.stack_free = (int)uxTaskGetStackHighWaterMark(NULL);
    tone_status.rms = (int)sqrt(energy / N);
    tone_status.p2p = vmax - vmin;

    // 2) Filter the block, sample by sample, keeping only the tone bands
    double filtered_energy = 0.0;
    for (int i = 0; i < N; i++) {
      x[i] = filter_step((float)(raw[i] - ADC_MID));
      filtered_energy += x[i] * x[i];
    }

    // 3) Goertzel at the two command frequencies (states reset every window)
    const double pA = goertzel_power(&gA, x, N);
    const double pB = goertzel_power(&gB, x, N);

    // 3b) Silence calibration: average the floor over CALIB_MS
    if (calib_left > 0) {
      detector_calib_add(&det, pA, pB);
      if (--calib_left == 0) {
        detector_calib_finish(&det, CALIB_BLOCKS);
        printf("Silence floor: PA=%.1f  PB=%.1f. Listening.\n", det.floor_pA,
               det.floor_pB);
        tone_status.calibrating = 0;
      }
      continue;
    }

    // Estimated SNR of each tone vs. its own silence floor [dB]
    tone_status.snr_a_db = (int)(10.0 * log10(pA / det.floor_pA + 1e-12));
    tone_status.snr_b_db = (int)(10.0 * log10(pB / det.floor_pB + 1e-12));

    // 4) Decision: above the floor, dominant, unambiguous, long enough.
    const int new_detected = detector_step(
        &det, pA, pB, goertzel_relative(pA, filtered_energy, N),
        goertzel_relative(pB, filtered_energy, N));

    if (new_detected != detected) {
      detected = new_detected;
      tone_status.detected = detected;
      if (detected == 0) {
        printf(">>> no tone\n");
      } else {
        printf(">>> DETECTED: TONE %c\n", detected == 1 ? 'A' : 'B');
        if (send_tone(detected))
          tone_status.sent++;
        else
          tone_status.failed++;
        tone_status.last_tone = detected;
        tone_status.last_tone_ms = to_ms_since_boot(get_absolute_time());
      }
    }
  }
}
