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
#define REG_CALIB_TP  0x88  // T1..T3, P1..P9, 24 bytes
#define REG_CALIB_H1  0xA1  // H1, 1 byte
#define REG_CALIB_H2  0xE1  // H2..H6, 7 bytes

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;

// Factory calibration, unique for every sensor
static uint16_t T1, P1;
static int16_t  T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
static uint8_t  H1, H3;
static int16_t  H2, H4, H5;
static int8_t   H6;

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

    uint8_t tp_calib[24];
     // calibration parameters readout 
    if (read_regs(REG_CALIB_TP, tp_calib, sizeof(tp_calib)) != ESP_OK) return false;

    T1 = u16(&tp_calib[0]);   
    T2 = u16(&tp_calib[2]);   
    T3 = u16(&tp_calib[4]);
    P1 = u16(&tp_calib[6]);   
    P2 = u16(&tp_calib[8]);   
    P3 = u16(&tp_calib[10]);
    P4 = u16(&tp_calib[12]);  
    P5 = u16(&tp_calib[14]);  
    P6 = u16(&tp_calib[16]);
    P7 = u16(&tp_calib[18]);  
    P8 = u16(&tp_calib[20]);  
    P9 = u16(&tp_calib[22]);
    
        // Humidity calibration: H1 is stored separately from H2..H6
    uint8_t h_calib[7];
    if (read_regs(REG_CALIB_H1, &H1, 1) != ESP_OK) return false;
    if (read_regs(REG_CALIB_H2, h_calib, sizeof(h_calib)) != ESP_OK) return false;

    H2 = u16(&h_calib[0]);
    H3 = h_calib[2];
    // H4 and H5 are signed 12-bit values sharing h_calib[4]
    H4 = ((int8_t)h_calib[3] * 16) | (h_calib[4] & 0x0F);
    H5 = ((int8_t)h_calib[5] * 16) | (h_calib[4] >> 4);
    H6 = (int8_t)h_calib[6];

    // 0xF5: filter x16. 0xF2: humidity x1. 0xF4: temp x2, pressure x16, normal mode
    // 0xF2 takes effect only after the write to 0xF4
    return write_reg(0xF5, 0x10) == ESP_OK
        && write_reg(0xF2, 0x01) == ESP_OK
        && write_reg(0xF4, 0x57) == ESP_OK;
}

bool baro_read(float *pressure_pa, float *temp_c, float *humidity_pct)
{
    uint8_t reg = 0xF7; // address of result 
    uint8_t res[8]; 
    if (read_regs(reg, res, sizeof(res)) != ESP_OK) return false;
    // 20-bit values: msb, lsb, upper 4 bits of xlsb
    int32_t adc_p = (res[0] << 12) | (res[1] << 4) | (res[2] >> 4);
    int32_t adc_t = (res[3] << 12) | (res[4] << 4) | (res[5] >> 4);
    int32_t adc_h = (res[6] << 8)  |  res[7];

    // Reset values: the measurement was skipped or the sensor is asleep
    if (adc_p == 0x80000 || adc_t == 0x80000 || adc_h == 0x8000) return false;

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

    // Humidity compensation, Bosch datasheet 4.2.3
    double dt = t_fine - 76800.0;  // deviation from 15 °C
    double offset = H4 * 64.0 + H5 / 16384.0 * dt;
    double scale = H2 / 65536.0
                 * (1.0 + H6 / 67108864.0 * dt * (1.0 + H3 / 67108864.0 * dt));
    double h = (adc_h - offset) * scale;
    h *= 1.0 - H1 * h / 524288.0;  // nonlinearity correction

    if (h > 100.0) h = 100.0;
    if (h < 0.0) h = 0.0;

    *pressure_pa = (float)p;
    *temp_c = (float)(t_fine / 5120.0);
    *humidity_pct = (float)h;

    return true;
}

void baro_task(void *arg)
{
    float p, t, h;
    double sum = 0;
    int n = 0;

    vTaskDelay(pdMS_TO_TICKS(2000));    // let the built-in filter settle
    while (n < 50) {                    // average ground pressure
        if (baro_read(&p, &t, &h)) { sum += p; n++; }
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    float p0 = sum / n;
    printf("baro: ground pressure %.1f Pa\n", p0);

    QueueHandle_t queue = arg;
    while (1) {
        baro_t b = { 0 };
        b.valid = baro_read(&p, &t, &h);
        b.time_us = esp_timer_get_time();
        if (b.valid) {
            b.alt_m = 44330.0f * (1.0f - powf(p / p0, 0.1903f));
            b.pressure_pa = p;
            b.temp_c = t;
            b.humidity_pct = h;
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
    
    if (err != ESP_OK || id != 0x60) return false;
    return baro_configure();
}