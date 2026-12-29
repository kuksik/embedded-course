// #include "driver/gpio.h"|
#include "esp_timer.h"
#include "baro.h"
#include "mem.h"
#include "wifi.h" 
#include "telemetry.h"
#include "command.h"
#include <stdio.h>                  // [C] gives printf
#include "freertos/FreeRTOS.h"      // [RTOS] FreeRTOS base, include first
#include "freertos/task.h"          // [RTOS] gives vTaskDelay
#include "freertos/queue.h"
#include "driver/ledc.h"            // [IDF] hardware PWM control (LEDC)
#include "esp_adc/adc_oneshot.h"    // [IDF] single-shot ADC reads
#include "esp_err.h"                // [IDF] error codes and ESP_ERROR_CHECK
#include "state.h"
#include <stdbool.h>

#define PIN_LED 5                   // [ours] LED on GPIO5
#define POT_CH  ADC_CHANNEL_3       // [ours] potentiometer channel: channel 3 = GPIO4
#define DUTY_MAX 1023
#define CONTROL_PERIOD_MS 20
#define FILTER_TAU_MS     450.0f

static adc_oneshot_unit_handle_t adc;
static QueueHandle_t state_queue;
static QueueHandle_t baro_queue;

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


static void control_task(void *arg)
{
    int missed = 0;
    // Alpha depends on the period, so derive it from the time constant
    const float alpha = CONTROL_PERIOD_MS / (FILTER_TAU_MS + CONTROL_PERIOD_MS);
    float filtered = 0;
    bool first = true;
    int raw = 0;
    int tick = 0;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        tick++;
        command_poll();

        // On a read error keep the previous value instead of rebooting
        esp_err_t err = adc_oneshot_read(adc, POT_CH, &raw);
        if (err != ESP_OK) {
            printf("ADC: %s\n", esp_err_to_name(err));
        } else if (first) {
            filtered = raw;
            first = false;
        } else {
            filtered += alpha * (raw - filtered);
        }

        bool failsafe = !command_link_ok();
        int duty = 0;
        if (failsafe) {
            duty = (tick / 5) % 2 ? DUTY_MAX : 0;   // 5 Hz blink
        } else if (command_led_enabled()) {
            duty = (int)filtered / 4;
        }
        led_set(duty);

        state_t s = {
            .pot_mv = (int)(filtered * 3100 / 4095),
            .pot_raw = raw,
            .duty = duty,
            .failsafe = failsafe,
            .missed = missed,
        };
        xQueueOverwrite(state_queue, &s);   // replace the old state, never block

        // Fixed rate: the time spent above does not shift the period
        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS)) == pdFALSE) {
            missed++;
        }
    }
}

static void telemetry_task(void *arg)
{
    state_t s;
    while (1) {
        xQueueReceive(state_queue, &s, portMAX_DELAY);   // sleep until data arrives
        mem_get_heap(&s.heap_free_kb, &s.heap_min_kb, &s.heap_largest_kb);
        baro_t b = { 0 };
        xQueuePeek(baro_queue, &b, 0);   // copy without removing, never wait
        if (esp_timer_get_time() - b.time_us > 500 * 1000) {
           b.valid = false;
        }
        telemetry_send(&s, &b);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// we write app_main, and ESP-IDF calls it after the board boots
void app_main(void)
{
    mem_print_chip();
    led_init();

    adc_oneshot_unit_init_cfg_t unit = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &adc));
    adc_oneshot_chan_cfg_t chan = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, POT_CH, &chan));

    wifi_start();
    telemetry_init();
    command_init();

    state_queue = xQueueCreate(1, sizeof(state_t));
    configASSERT(state_queue);

    baro_queue = xQueueCreate(1, sizeof(baro_t));
    configASSERT(baro_queue);

    // name, stack in bytes, argument, priority, handle, core
    BaseType_t control_created = xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, 10, NULL, 1);
    configASSERT(control_created == pdPASS);   // stop at startup if the task was not created

    BaseType_t telemetry_created = xTaskCreatePinnedToCore(telemetry_task, "telemetry", 4096, NULL, 5, NULL, 0);
    configASSERT(telemetry_created == pdPASS);

    if (baro_init()) {
        BaseType_t baro_created = xTaskCreatePinnedToCore(baro_task, "baro", 4096, baro_queue, 4, NULL, 0);
        configASSERT(baro_created == pdPASS);
    }
}