#include "led_status.h"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <stdatomic.h>

static atomic_bool s_active = false;
static atomic_int  s_rssi   = -90;

static void led_write(bool on)
{
#if CONFIG_RID_LED_GPIO >= 0
#if CONFIG_RID_LED_ACTIVE_HIGH
    gpio_set_level((gpio_num_t)CONFIG_RID_LED_GPIO, on ? 1 : 0);
#else
    gpio_set_level((gpio_num_t)CONFIG_RID_LED_GPIO, on ? 0 : 1);
#endif
#else
    (void)on;
#endif
}

/**
 * Map RSSI (-90..-40 dBm) to half-period blink duration (300..60 ms).
 * Stronger signal => faster blink.
 */
static uint32_t rssi_to_half_period_ms(int rssi)
{
    if (rssi >= -45) {
        return 60;
    }
    if (rssi <= -85) {
        return 300;
    }
    /* Linear interpolation from (-85 -> 300 ms) to (-45 -> 60 ms) */
    int delta = rssi - (-85); /* 0..40 */
    return (uint32_t)(300 - (delta * 240) / 40);
}

static void led_task(void *arg)
{
    (void)arg;
    bool state = false;

    for (;;) {
        bool active = atomic_load(&s_active);
        if (active) {
            int rssi = atomic_load(&s_rssi);
            uint32_t half_ms = rssi_to_half_period_ms(rssi);
            state = !state;
            led_write(state);
            vTaskDelay(pdMS_TO_TICKS(half_ms));
        } else {
            /* Idle: brief 80 ms heartbeat pulse every 2 s */
            led_write(true);
            vTaskDelay(pdMS_TO_TICKS(80));
            led_write(false);
            /* Break idle wait into short slices so alerts trigger immediately */
            for (int i = 0; i < 19 && !atomic_load(&s_active); ++i) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            state = false;
        }
    }
}

void led_status_init(void)
{
#if CONFIG_RID_LED_GPIO >= 0
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << CONFIG_RID_LED_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    led_write(false);
    xTaskCreate(led_task, "led_status", 2048, NULL, 2, NULL);
#endif
}

void led_status_set(bool active, int8_t strongest_rssi)
{
    atomic_store(&s_rssi, (int)strongest_rssi);
    atomic_store(&s_active, active);
}
