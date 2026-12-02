#include "can.h"
#include "circle.h"
#include "command.h"
#include "modes.h"
#include "motors.h"
#include "pico/stdlib.h"
#include "pololu_zumo_2040_robot.h"
#include "pose.h"
#include <stdio.h>

#define ZUMO_RGB_CLK_PIN 6

static follower_mode_t mode = MODE_IDLE; // the web page selects the mode

static void enter_mode(follower_mode_t m) {
  mode = m;
  modes_reset();
  printf("[MODE] %s\n", modes_name(mode));
}

// Gray-circle requests switch to that mode first, so the reset on entry cannot
// cancel them. Selecting a mode again restarts it from its start point.
static void apply_command(const command_t *c) {
  switch (c->id) {
  case CMD_SET_MODE:
    enter_mode(c->mode);
    break;
  case CMD_GRAY_START:
    if (mode != MODE_GRAY_CIRCLE)
      enter_mode(MODE_GRAY_CIRCLE);
    modes_gray_start(c->r_m, c->r0_m);
    break;
  case CMD_GRAY_CALIBRATE:
    if (mode != MODE_GRAY_CIRCLE)
      enter_mode(MODE_GRAY_CIRCLE);
    modes_gray_calibrate(c->r0_m);
    break;
  case CMD_GRAY_STOP:
    if (mode == MODE_GRAY_CIRCLE)
      modes_gray_stop();
    break;
  case CMD_MUTE:
    circle_set_muted(c->mute);
    break;
  case CMD_HEARTBEAT:
    break;
  }
}

int main(void) {
  stdio_init_all();
  sleep_ms(5000);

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
  enter_mode(mode);

  while (true) {
    can_poll();
    pose_check_stale();

    command_t command;
    if (command_take(&command))
      apply_command(&command);

    // Button A: emergency stop in every mode.
    if (button_a_is_pressed() && mode != MODE_IDLE)
      enter_mode(MODE_IDLE);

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
