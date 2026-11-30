#include "can.h"
#include "modes.h"
#include "motors.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "pose.h"
#include <pico/time.h>
#include <stdio.h>

#define ZUMO_RGB_CLK_PIN 6

static follower_mode_t mode = MODE_WAYPOINTS;

int main(void) {
  stdio_init_all();
  sleep_ms(5000);

  // GP3 (MOSI) is also the RGB LED data line: keep its clock (GP6) low.
  gpio_init(ZUMO_RGB_CLK_PIN);
  gpio_put(ZUMO_RGB_CLK_PIN, 0);
  gpio_set_dir(ZUMO_RGB_CLK_PIN, GPIO_OUT);

  motors_init();
  motors_set_speeds(0, 0);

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
    can_poll();
    pose_check_stale();

    if ((int)mode != active_mode) {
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
