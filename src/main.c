#include "wifi.h" 
#include "telemetry.h"
#include "command.h"
#include <stdio.h>                  // [C] gives printf
#include "freertos/FreeRTOS.h"      // [RTOS] FreeRTOS base, include first
#include "freertos/task.h"          // [RTOS] gives vTaskDelay
#include "driver/ledc.h"            // [IDF] hardware PWM control (LEDC)
#include "esp_adc/adc_oneshot.h"    // [IDF] single-shot ADC reads
#include "esp_err.h"                // [IDF] error codes and ESP_ERROR_CHECK
#include <stdbool.h>

#define PIN_LED 5                   // [ours] LED on GPIO5
#define POT_CH  ADC_CHANNEL_3       // [ours] potentiometer channel: channel 3 = GPIO4
#define DUTY_MAX 1023

// [ours] configures PWM for the LED, once
static void led_init(void)
{
    ledc_timer_config_t timer = {               // [IDF] type: PWM timer settings
        .speed_mode = LEDC_LOW_SPEED_MODE,      // channel group, the only one on S3
        .timer_num = LEDC_TIMER_0,              // use timer 0 out of four
        .duty_resolution = LEDC_TIMER_10_BIT,   // divide the period into 1024 steps
        .freq_hz = 5000,                        // 5000 periods per second
        .clk_cfg = LEDC_AUTO_CLK,               // clock source chosen by ESP-IDF
    };
    // ledc_timer_config [IDF]: writes these settings into the timer
    // ESP_ERROR_CHECK [IDF]: if an error is returned, prints it and reboots the board
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t channel = {           // [IDF] type: PWM channel settings
        .gpio_num = PIN_LED,                    // which pin to output the signal on
        .speed_mode = LEDC_LOW_SPEED_MODE,      // same group as the timer
        .channel = LEDC_CHANNEL_0,              // use channel 0
        .timer_sel = LEDC_TIMER_0,              // take timing from timer 0
        .duty = 0,                              // LED off at startup
    };
    // ledc_channel_config [IDF]: links the pin, channel, and timer, starts PWM
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

// [ours] sets brightness: 0 = off, 1023 = max
static void led_set(uint32_t duty)
{
    // ledc_set_duty [IDF]: writes the new value, but doesn't apply it yet
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    // ledc_update_duty [IDF]: applies the value that was written
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

// we write app_main, and ESP-IDF calls it after the board boots
void app_main(void)
{
    printf("app_main 0 \n");
    led_init();                                 // [ours] set up PWM
    printf("app_main 1 \n");
    wifi_start();                  // in app_main, right after led_init()
    printf("app_main 2 \n");
    telemetry_init();
    printf("app_main 3 \n");
    command_init();

    adc_oneshot_unit_handle_t adc;              // [IDF] type: ADC handle, empty for now
    adc_oneshot_unit_init_cfg_t unit = {        // [IDF] type: which ADC to create
        .unit_id = ADC_UNIT_1                   // the first one, since the second interferes with Wi-Fi
    };
    // adc_oneshot_new_unit [IDF]: creates the ADC and puts the handle into adc
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &adc));

    adc_oneshot_chan_cfg_t chan = {             // [IDF] type: ADC channel settings
        .atten = ADC_ATTEN_DB_12,               // attenuation, to measure up to almost 3.3V
        .bitwidth = ADC_BITWIDTH_12,            // result is 12 bits: 0..4095
    };
    // adc_oneshot_config_channel [IDF]: applies the settings to channel 3
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, POT_CH, &chan));

    int tick = 0;
    float filtered = 0;
    bool first = true;

    while (1) {                                 // endless main loop
        tick++;
        command_poll();

        int raw = 0;                            // the measurement result will go here
        // adc_oneshot_read [IDF]: takes one measurement and writes it into raw
        ESP_ERROR_CHECK(adc_oneshot_read(adc, POT_CH, &raw));
        // printf("raw %d, diff %.1f\n", raw, 0.1f * (raw - filtered));
        if (first) {
            filtered = raw;     // start from the real value, not from 0
            first = false;
        } else {
            filtered += 0.1f * (raw - filtered);
        }

        bool failsafe = !command_link_ok();
        int duty = 0;

        if (failsafe) {
            duty = (tick / 2) % 2 ? DUTY_MAX : 0;   // fast blink, 5 Hz
        } else if (command_led_enabled()) {
            duty = (int)filtered / 4;
        }

        led_set(duty);                    // [ours] 0..4095 -> 0..1023, into brightness
        // printf("filtered %.1f\n", filtered);                // [C] prints the number to the monitor
        // printf("raw %d  filtered %.1f  wifi %d\n", raw, filtered, wifi_is_connected());

        // Loop runs at 20 Hz, telemetry at 10 Hz
        if (++tick % 2 == 0) {
            telemetry_send(raw, (int)(filtered * 3100 / 4095), duty, failsafe);
        }

        // vTaskDelay [RTOS]: puts the task to sleep for the given number of ticks
        // pdMS_TO_TICKS [RTOS]: macro that converts milliseconds to ticks
        vTaskDelay(pdMS_TO_TICKS(50));

    }
}