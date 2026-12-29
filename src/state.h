#pragma once
#include <stdbool.h>

typedef struct {
    int pot_mv;
    int pot_raw;
    int duty;
    int failsafe;
    int missed;
    int heap_free_kb;
    int heap_min_kb;
    int heap_largest_kb;
} state_t;

typedef struct {
    float alt_m;
    int64_t time_us;   // when it was measured
    bool valid;      // false when the last read failed
} baro_t;
