#ifndef BLE_SCANNER_H
#define BLE_SCANNER_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t adv_frames_rx;
    uint32_t odid_frames_parsed;
    uint32_t queue_drops;
    bool     synced;
    bool     scanning;
} ble_scanner_stats_t;

/**
 * Initialize NimBLE in strictly passive Observer-only mode (no SCAN_REQ, no TX).
 */
esp_err_t ble_scanner_init(QueueHandle_t frame_queue);

/**
 * Start a passive BLE scan slice for `duration_ms` milliseconds.
 * Safe to call repeatedly in a Wi-Fi / BLE time-slicing loop.
 */
esp_err_t ble_scanner_start_slice(uint32_t duration_ms);

/**
 * Stop an active BLE scan slice if currently running.
 */
void ble_scanner_stop(void);

/**
 * Snapshot BLE scanner runtime counters.
 */
void ble_scanner_get_stats(ble_scanner_stats_t *out);

#endif /* BLE_SCANNER_H */
