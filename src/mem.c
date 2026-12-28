#include <stdio.h>
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "mem.h"

#define KB(x) ((unsigned)((x) / 1024))

void mem_print_chip(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash = 0;
    esp_flash_get_physical_size(NULL, &flash);

    printf("Cores: %d, revision: %d\n", chip.cores, chip.revision);
    printf("Flash: %u MB\n", KB(flash) / 1024);
    printf("PSRAM: %u KB\n", KB(heap_caps_get_total_size(MALLOC_CAP_SPIRAM)));
}

void mem_get_heap(int *free_kb, int *min_kb, int *largest_kb)
{
    *free_kb = KB(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    *min_kb = KB(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
    *largest_kb = KB(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}