#pragma once
#include <stdbool.h>

bool baro_init(void);   // true if the sensor was found
bool baro_read(float *pressure_pa, float *temp_c, float *humidity_pct);
void baro_task(void *arg);   // arg: QueueHandle_t to publish baro_t into