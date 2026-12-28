#include <stdio.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "baro.h"

#define PIN_SDA     GPIO_NUM_8
#define PIN_SCL     GPIO_NUM_9
#define REG_CHIP_ID 0xD0

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;

bool baro_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_SDA,
        .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    // Ask every address "are you there?"
    int found = 0;
    for (int addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(bus, addr, 20) == ESP_OK) {
            printf("I2C: device at 0x%02X\n", addr);
            if (addr == 0x76 || addr == 0x77) {
                found = addr;
            }
        }
    }
    if (!found) {
        printf("baro: not found\n");
        return false;   // the board must keep working without it
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = found,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &dev));

    // Write the register number, then read one byte back
    uint8_t reg = REG_CHIP_ID, id = 0;
    esp_err_t err = i2c_master_transmit_receive(dev, &reg, 1, &id, 1, 100);
    printf("baro: chip id 0x%02X (%s)\n", id, esp_err_to_name(err));
    return err == ESP_OK && (id == 0x60 || id == 0x58);
}