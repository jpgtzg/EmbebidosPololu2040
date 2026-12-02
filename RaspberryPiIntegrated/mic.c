// Microphone acquisition: ADC sampled at MIC_FS into two DMA buffers that chain
// into each other, so the CPU can process one block while the other fills.

#include "mic.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include <string.h>

#define ADC_PIN 26

static uint16_t dma_buf[2][MIC_BLOCK];
static int dma_ch[2];

static TaskHandle_t processing_task;
static volatile int ready_buf = -1;

static void dma_irq_handler(void) {
  for (int i = 0; i < 2; i++) {
    if (dma_channel_get_irq0_status(dma_ch[i])) {
      dma_channel_acknowledge_irq0(dma_ch[i]);
      dma_channel_set_write_addr(dma_ch[i], dma_buf[i], false);
      ready_buf = i;

      BaseType_t woken = pdFALSE;
      vTaskNotifyGiveFromISR(processing_task, &woken);
      portYIELD_FROM_ISR(woken);
    }
  }
}

void mic_init(TaskHandle_t task) {
  processing_task = task;

  adc_init();
  adc_gpio_init(ADC_PIN);
  adc_select_input(ADC_PIN - 26);

  adc_fifo_setup(true, true, 1, false, false);

  // this ensures that the ADC runs in sync with MIC_FS
  adc_set_clkdiv(48000000.0f / MIC_FS - 1.0f);

  dma_ch[0] = dma_claim_unused_channel(true);
  dma_ch[1] = dma_claim_unused_channel(true);

  for (int i = 0; i < 2; i++) {
    dma_channel_config c = dma_channel_get_default_config(dma_ch[i]);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    // when this channel finishes its samples, it starts the other one
    // automatically so the ADC is never left without a buffer
    // and the CPU can process the full buffer meanwhile
    channel_config_set_chain_to(&c, dma_ch[1 - i]);
    dma_channel_configure(dma_ch[i], &c, dma_buf[i], &adc_hw->fifo, MIC_BLOCK,
                          false);
    dma_channel_set_irq0_enabled(dma_ch[i], true);
  }
  irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
  irq_set_enabled(DMA_IRQ_0, true);

  adc_fifo_drain();
  dma_channel_start(dma_ch[0]);
  adc_run(true);
}

bool mic_take_block(uint16_t out[MIC_BLOCK]) {
  uint32_t irq = save_and_disable_interrupts();
  int i = ready_buf;
  ready_buf = -1;
  restore_interrupts(irq);

  if (i < 0)
    return false;
  memcpy(out, dma_buf[i], MIC_BLOCK * sizeof(uint16_t));
  return true;
}
