// CAN bus bring-up and frame reception (MCP2515).

#include "can.h"
#include "circle.h"
#include "mcp2515.h"
#include "pico/stdlib.h"
#include "pose.h"
#include <stdio.h>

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

  printf("Loopback result: ID=0x%03X DLC=%d Data=", (unsigned)rx_frame.id,
         rx_frame.dlc);
  for (int i = 0; i < rx_frame.dlc; i++)
    printf("%02X ", rx_frame.data[i]);
  printf("-> %s\n", ok ? "PASS" : "FAIL");

  return ok;
}

bool can_setup(void) {
  mcp2515_init();
  if (!mcp2515_set_bitrate_500kbps_8mhz())
    printf("CAN bitrate setup failed\n");

  bool ok = run_loopback_self_test();
  if (!ok) {
    printf("Self-test FAILED. Check wiring/crystal frequency before trusting "
           "the bus.\n");
  } else {
    printf("Self-test PASSED. Switching to NORMAL mode.\n");
  }

  if (!mcp2515_set_mode(MCP2515_MODE_NORMAL))
    printf("CAN could not enter NORMAL mode\n");

  pose_reset_timer();
  return ok;
}

bool can_poll(void) {
  bool gray_cmd = false;
  while (mcp2515_message_available()) {
    can_frame_t rx;
    if (!mcp2515_read_message(&rx))
      break;
    if (circle_handle_frame(&rx))
      gray_cmd = true;
    else
      pose_handle_frame(&rx);
  }
  return gray_cmd;
}
