#pragma once
#include <stdbool.h>

void command_init(void);
void command_poll(void);          // read all pending packets, never blocks
bool command_link_ok(void);
bool command_led_enabled(void);