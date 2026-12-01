#pragma once

#include <stdbool.h>

bool can_setup(void);
// Drains the receive buffer. Returns true if a gray-circle command arrived.
bool can_poll(void);
