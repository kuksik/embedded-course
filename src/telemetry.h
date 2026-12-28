#pragma once

void telemetry_init(void);
void telemetry_send(int pot_raw, int pot_mv, int duty, int failsafe);