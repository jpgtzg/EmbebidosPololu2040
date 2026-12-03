// Juan Pablo Gutierrez`
// CAN bus bring-up and the shared, mutex-protected send (MCP2515).

#include "can_bus.h"
#include "FreeRTOS.h"
#include "pico/stdlib.h"
#include "semphr.h"
#include <stdio.h>

static SemaphoreHandle_t can_mutex;
static can_stats_t stats;

static bool run_loopback_self_test(void) {
  printf("Running MCP2515 loopback self-test...\n");
  if (!mcp2515_set_mode(MCP2515_MODE_LOOPBACK)) {
    printf("Could not enter LOOPBACK mode\n");
    return false;
  }

  can_frame_t tx_frame = {
      .id = 0x123, .dlc = 4, .data = {0xDE, 0xAD, 0xBE, 0xEF}};

  if (!mcp2515_send_message(&tx_frame)) {
    printf("Loopback TX failed\n");
    return false;
  }

  sleep_ms(50);

  can_frame_t rx_frame;
  if (!mcp2515_read_message(&rx_frame)) {
    printf("Loopback RX failed: no message received\n");
    return false;
  }

  bool ok = (rx_frame.id == tx_frame.id) && (rx_frame.dlc == tx_frame.dlc);
  for (int i = 0; i < rx_frame.dlc && ok; i++) {
    if (rx_frame.data[i] != tx_frame.data[i])
      ok = false;
  }

  printf("Loopback result: ID=0x%03X DLC=%d -> %s\n", (unsigned)rx_frame.id,
         rx_frame.dlc, ok ? "PASS" : "FAIL");

  return ok;
}

void can_bus_init(void) {
  can_mutex = xSemaphoreCreateMutex();

  mcp2515_init();
  if (!mcp2515_set_bitrate_500kbps_8mhz())
    printf("CAN bitrate setup failed\n");

  while (!run_loopback_self_test()) {
    printf("Self-test FAILED. Check wiring/crystal frequency, retrying...\n");
    sleep_ms(1000);
  }
  printf("Self-test PASSED. Switching to NORMAL mode.\n");

  if (!mcp2515_set_mode(MCP2515_MODE_NORMAL))
    printf("CAN could not enter NORMAL mode\n");
}

bool can_bus_send(const can_frame_t *frame) {
  xSemaphoreTake(can_mutex, portMAX_DELAY);
  bool ok = mcp2515_send_message(frame);
  stats.last_ok = ok;
  if (ok) {
    stats.sent++;
    stats.last_ack_ms = to_ms_since_boot(get_absolute_time());
  } else {
    stats.failed++;
  }
  xSemaphoreGive(can_mutex);
  return ok;
}

can_stats_t can_bus_stats(void) {
  xSemaphoreTake(can_mutex, portMAX_DELAY);
  can_stats_t copy = stats;
  xSemaphoreGive(can_mutex);
  return copy;
}
