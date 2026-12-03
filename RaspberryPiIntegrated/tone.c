// Tone detection: Goertzel at the two command frequencies, with a silence
// calibration and a hold time so only a sustained tone counts as a command.

#include "tone.h"
#include "FreeRTOS.h"
#include "can_bus.h"
#include "goertzel.h"
#include "mic.h"
#include "pico/stdlib.h"
#include "task.h"
#include <math.h>
#include <stdio.h>

#define N MIC_BLOCK
#define TONE_A_HZ 1000.0 // k = 30, 30 periods per window
#define TONE_B_HZ 1500.0 // k = 45, exactly 45 periods per window

#define CALIB_MS 2000
#define TONE_SNR_DB 10.0
#define DOMINANCE 4.0
#define REL_MIN 0.05
#define HOLD_BLOCKS 4 // 4 consecutive valid windows

#define CALIB_BLOCKS ((CALIB_MS * MIC_FS) / (N * 1000))
#define SEND_TRIES 3

tone_status_t tone_status = {.calibrating = 1};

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

  mic_init(xTaskGetCurrentTaskHandle());
  printf("Tone Task (Core %u): A=%.0f Hz, B=%.0f Hz, window %.1f ms\n",
         get_core_num(), TONE_A_HZ, TONE_B_HZ, 1000.0 * N / MIC_FS);
  printf("Calibrating silence floor for %d ms - keep quiet...\n", CALIB_MS);

  static uint16_t raw[N];
  static double x[N];

  int calib_left = CALIB_BLOCKS;
  double cal_pA = 0, cal_pB = 0;
  double floor_pA = 1.0, floor_pB = 1.0;

  int last_cand = 0, streak = 0, detected = 0;

  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (!mic_take_block(raw))
      continue;

    // 1) Remove DC bias (mic output sits at ~Vcc/2 = ~2048 counts)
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

    // 2) Goertzel at the two command frequencies (states reset every window)
    const double pA = goertzel_power(&gA, x, N);
    const double pB = goertzel_power(&gB, x, N);
    const double relA = goertzel_relative(pA, energy, N);
    const double relB = goertzel_relative(pB, energy, N);

    // 2b) Silence calibration: average the floor over CALIB_MS
    if (calib_left > 0) {
      cal_pA += pA;
      cal_pB += pB;
      if (--calib_left == 0) {
        floor_pA = fmax(cal_pA / CALIB_BLOCKS, 1e-3);
        floor_pB = fmax(cal_pB / CALIB_BLOCKS, 1e-3);
        printf("Silence floor: PA=%.1f  PB=%.1f. Listening.\n", floor_pA,
               floor_pB);
        tone_status.calibrating = 0;
      }
      continue;
    }

    // Estimated SNR of each tone vs. its own silence floor [dB]
    const double snrA = 10.0 * log10(pA / floor_pA + 1e-12);
    const double snrB = 10.0 * log10(pB / floor_pB + 1e-12);
    tone_status.snr_a_db = (int)snrA;
    tone_status.snr_b_db = (int)snrB;

    // 3) Decision: above the floor, dominant, unambiguous, long enough.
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
