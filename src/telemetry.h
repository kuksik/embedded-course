#pragma once
#include "state.h"

void telemetry_init(void);
void telemetry_send(const state_t *s);