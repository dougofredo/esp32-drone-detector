#ifndef WIFI_SNIFFER_H
#define WIFI_SNIFFER_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t mgmt_frames_rx;
    uint32_t drone_frames_parsed;
    uint32_t queue_drops;
    uint8_t  current_channel;
    bool     rx_enabled;
} wifi_sniffer_stats_t;

/**
 * Initialize Wi-Fi in strictly receive-only passive mode (UK/CE channels 1-13).
 * Never transmits frames, never connects to an AP, never opens a SoftAP.
 */
esp_err_t wifi_sniffer_init(QueueHandle_t frame_queue);

/**
 * Enable or pause Wi-Fi promiscuous reception (used during BLE time-slices).
 */
esp_err_t wifi_sniffer_set_enabled(bool enable);

/**
 * Tune 2.4 GHz receiver to channel 1..13 (HT20, no secondary channel).
 */
esp_err_t wifi_sniffer_set_channel(uint8_t channel);

/**
 * Snapshot Wi-Fi sniffer runtime counters.
 */
void wifi_sniffer_get_stats(wifi_sniffer_stats_t *out);

#endif /* WIFI_SNIFFER_H */
