#ifndef LED_STATUS_H
#define LED_STATUS_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Initialize the on-board status LED (CONFIG_RID_LED_GPIO) and start
 * the background blink task.
 */
void led_status_init(void);

/**
 * Update LED alert state based on currently active drones (seen within last 10s).
 *
 * @param active          True if at least one drone was detected within last 10s.
 * @param strongest_rssi  Strongest active drone RSSI in dBm (e.g. -35 to -95).
 */
void led_status_set(bool active, int8_t strongest_rssi);

#endif /* LED_STATUS_H */
