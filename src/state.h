#pragma once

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
