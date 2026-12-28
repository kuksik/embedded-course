#pragma once

void mem_print_chip(void);   // once at startup
void mem_get_heap(int *free_kb, int *min_kb, int *largest_kb);   // current internal heap stats, in KB