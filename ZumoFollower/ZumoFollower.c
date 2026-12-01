#include "can.h"
#include "circle.h"
#include "modes.h"
#include "motors.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "pose.h"
#include <pico/time.h>
#include <stdio.h>

#define ZUMO_RGB_CLK_PIN 6

static follower_mode_t mode = MODE_WAYPOINTS;

// Same command the web UI sends over CAN, built from a USB serial line.
static void gray_cmd(uint8_t cmd, long r_cm, long r0_cm) {
  can_frame_t f = {.id = CAN_ID_GRAY_CMD, .dlc = 6};
  f.data[1] = cmd;
  uint16_t r = (uint16_t)(r_cm * 10), r0 = (uint16_t)(r0_cm * 10);
  f.data[2] = r & 0xFF;
  f.data[3] = r >> 8;
  f.data[4] = r0 & 0xFF;
  f.data[5] = r0 >> 8;
  circle_handle_frame(&f);
  mode = MODE_GRAY_CIRCLE;
}

// USB serial test commands (one per line):
//   g          gray mode, robot still: sensors + buzzer only
//   s <cm> [r0] start the arc at <cm> (start radius r0 cm, default 10)
//   c [r0]     calibration sweep along the diagonal
//   x          stop        m  mute/unmute       w  back to waypoints mode
static void poll_usb_commands(void) {
  static char line[32];
  static int len = 0;
  int ch;
  while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
    if (ch != '\r' && ch != '\n') {
      if (len < (int)sizeof(line) - 1)
        line[len++] = (char)ch;
      continue;
    }
    if (len == 0)
      continue;
    line[len] = '\0';
    len = 0;
    long a = 0, b = 0;
    int n = sscanf(line + 1, "%ld %ld", &a, &b);
    switch (line[0]) {
    case 'g':
      mode = MODE_GRAY_CIRCLE;
      break;
    case 's':
      gray_cmd(GRAY_CMD_START, n >= 1 ? a : 0, n >= 2 ? b : 0);
      break;
    case 'c':
      gray_cmd(GRAY_CMD_CALIBRATE, 0, n >= 1 ? a : 0);
      break;
    case 'x':
      gray_cmd(GRAY_CMD_STOP, 0, 0);
      break;
    case 'm':
      gray_cmd(GRAY_CMD_MUTE, 0, 0);
      break;
    case 'w':
      mode = MODE_WAYPOINTS;
      break;
    default:
      printf("? commands: g | s <cm> [r0] | c [r0] | x | m | w\n");
    }
  }
}

int main(void) {
  stdio_init_all();
  sleep_ms(5000);

  // GP3 (MOSI) is also the RGB LED data line: keep its clock (GP6) low.
  gpio_init(ZUMO_RGB_CLK_PIN);
  gpio_put(ZUMO_RGB_CLK_PIN, 0);
  gpio_set_dir(ZUMO_RGB_CLK_PIN, GPIO_OUT);

  motors_init();
  motors_set_speeds(0, 0);
  circle_init(); // reflectance sensors, buzzer and encoders

  printf("\n--- ZumoFollower ---\n");

  while (true) {
    if (can_setup()) {
      break;
    }
    for (int i = 0; i < 8; i++) {
      yellow_led(i % 2 == 0);
      sleep_ms(500);
    }
  }
  yellow_led(false);

  absolute_time_t next_print = make_timeout_time_ms(250);
  int active_mode = -1;

  while (true) {
    // A command from the web UI switches to the gray-circle mode; the command
    // itself (start/stop/calibrate) was already applied inside can_poll().
    if (can_poll())
      mode = MODE_GRAY_CIRCLE;
    poll_usb_commands();
    pose_check_stale();

    // Button A: emergency stop in every mode.
    if (button_a_is_pressed()) {
      circle_stop("button A");
      mode = MODE_IDLE;
    }

    if ((int)mode != active_mode) {
      if (active_mode == MODE_GRAY_CIRCLE)
        circle_stop("mode change");
      active_mode = mode;
      modes_reset();
      printf("[MODE] %s\n", modes_name(mode));
    }

    bool fresh = pose_is_fresh();
    pose_t pose = current_pose();

    modes_rearm_check(&pose);
    modes_step(mode, fresh, &pose);

    if (time_reached(next_print)) {
      next_print = make_timeout_time_ms(250);
      modes_print_status(mode);
    }

    sleep_ms(2);
  }
}
