#include "esp_timer.h"
#include <stdint.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <stdio.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "baro.h"
#include "state.h"

#define PIN_SDA     GPIO_NUM_8
#define PIN_SCL     GPIO_NUM_9
#define REG_CHIP_ID 0xD0

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;

// Factory calibration, unique for every sensor
static uint16_t T1, P1;
static int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;

static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(dev, &reg, 1, buf, len, 100);
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    uint8_t msg[2] = { reg, value };
    return i2c_master_transmit(dev, msg, 2, 100);
}

static uint16_t u16(const uint8_t *b) { return b[0] | (b[1] << 8); }

static bool baro_configure(void)
{
    if (write_reg(0xE0, 0xB6) != ESP_OK) return false;   // soft reset
    vTaskDelay(pdMS_TO_TICKS(20));

    uint8_t c[24];
    if (read_regs(0x88, c, sizeof(c)) != ESP_OK) return false; // get scale params
    
    T1 = u16(c);      T2 = u16(c + 2);  T3 = u16(c + 4);
    P1 = u16(c + 6);  P2 = u16(c + 8);  P3 = u16(c + 10);
    P4 = u16(c + 12); P5 = u16(c + 14); P6 = u16(c + 16);
    P7 = u16(c + 18); P8 = u16(c + 20); P9 = u16(c + 22);
    
    // 0xF5: built-in filter x16. 0xF4: temp x2, pressure x16, continuous mode
    return write_reg(0xF5, 0x10) == ESP_OK && write_reg(0xF4, 0x57) == ESP_OK;
}

bool baro_read(float *pressure_pa, float *temp_c)
{
    uint8_t d[6];
    if (read_regs(0xF7, d, sizeof(d)) != ESP_OK) return false;
    // 20-bit values: msb, lsb, upper 4 bits of xlsb
    int32_t adc_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4);
    int32_t adc_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4);

    // Compensation formulas from the Bosch datasheet
    double a = (adc_t / 16384.0 - T1 / 1024.0) * T2;
    double b = adc_t / 131072.0 - T1 / 8192.0;
    double t_fine = a + b * b * T3;

    double v1 = t_fine / 2.0 - 64000.0;
    double v2 = v1 * v1 * P6 / 32768.0 + v1 * P5 * 2.0;
    v2 = v2 / 4.0 + P4 * 65536.0;
    v1 = (P3 * v1 * v1 / 524288.0 + P2 * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * P1;
    if (v1 == 0) return false;

    double p = (1048576.0 - adc_p - v2 / 4096.0) * 6250.0 / v1;
    p += (P9 * p * p / 2147483648.0 + p * P8 / 32768.0 + P7) / 16.0;

    *pressure_pa = (float)p;
    *temp_c = (float)(t_fine / 5120.0);
    return true;
}

void baro_task(void *arg)
{
    float p, t;
    double sum = 0;
    int n = 0;

    vTaskDelay(pdMS_TO_TICKS(2000));    // let the built-in filter settle
    while (n < 50) {                    // average ground pressure
        if (baro_read(&p, &t)) { sum += p; n++; }
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    float p0 = sum / n;
    printf("baro: ground pressure %.1f Pa\n", p0);

    QueueHandle_t queue = arg;
    while (1) {
        baro_t b = { 0 };
        b.valid = baro_read(&p, &t);
        b.time_us = esp_timer_get_time();
        if (b.valid) {
            b.alt_m = 44330.0f * (1.0f - powf(p / p0, 0.1903f));
        }
        xQueueOverwrite(queue, &b);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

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
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus)); // prepare connector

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
    
    if (err != ESP_OK || (id != 0x60 && id != 0x58)) return false;
    return baro_configure();
}