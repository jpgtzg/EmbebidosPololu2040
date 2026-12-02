#include "FreeRTOS.h"
#include "can_bus.h"
#include "localisation.h"
#include "pico/stdlib.h"
#include "task.h"
#include "tone.h"
#include <stdio.h>

TaskHandle_t LocalisationTaskHandle;
TaskHandle_t ToneTaskHandle;

int main() {
  stdio_init_all();
  sleep_ms(2000); // let the host enumerate the USB serial port

  can_bus_init();

  xTaskCreate(localisation_task, "Localisation", 2048, NULL,
              tskIDLE_PRIORITY + 1, &LocalisationTaskHandle);
  xTaskCreate(tone_task, "Tone", 2048, NULL, tskIDLE_PRIORITY + 1,
              &ToneTaskHandle);

  vTaskCoreAffinitySet(LocalisationTaskHandle, (1 << 0));
  vTaskCoreAffinitySet(ToneTaskHandle, (1 << 1));

  vTaskStartScheduler(); // never returns
  while (true) {
  }
}
