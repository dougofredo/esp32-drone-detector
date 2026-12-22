#include "wifi_sniffer.h"
#include "odid_parser.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

#include <stdatomic.h>
#include <string.h>

static const char *TAG = "wifi_sniffer";

static QueueHandle_t s_frame_queue = NULL;
static atomic_uint   s_mgmt_rx     = 0;
static atomic_uint   s_parsed_ok   = 0;
static atomic_uint   s_queue_drops = 0;
static atomic_uchar  s_current_ch  = 1;
static atomic_bool   s_rx_enabled  = false;

static void wifi_promiscuous_rx_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (!buf || type != WIFI_PKT_MGMT || !s_frame_queue) {
        return;
    }

    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.sig_len <= 28) {
        return;
    }

    atomic_fetch_add(&s_mgmt_rx, 1);

    /* Strip trailing 4-byte 802.11 FCS reported by ESP32 RX hardware */
    size_t frame_len = (size_t)pkt->rx_ctrl.sig_len - 4U;
    uint8_t ch = (uint8_t)pkt->rx_ctrl.channel;
    if (ch == 0) {
        ch = atomic_load(&s_current_ch);
    }

    drone_parsed_frame_t parsed;
    if (odid_parse_wifi_frame(pkt->payload, frame_len, (int8_t)pkt->rx_ctrl.rssi, ch, &parsed)) {
        atomic_fetch_add(&s_parsed_ok, 1);
        if (xQueueSend(s_frame_queue, &parsed, 0) != pdTRUE) {
            atomic_fetch_add(&s_queue_drops, 1);
        }
    }
}

esp_err_t wifi_sniffer_init(QueueHandle_t frame_queue)
{
    s_frame_queue = frame_queue;

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    /*
     * STA mode is required by ESP-IDF to enter promiscuous RX mode.
     * We NEVER call esp_wifi_connect(), esp_wifi_scan_start(), or esp_wifi_80211_tx(),
     * keeping the radio strictly receive-only.
     */
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    /* UK / CE 2.4 GHz regulatory channels 1-13 */
    wifi_country_t country = {
        .cc     = "GB",
        .schan  = 1,
        .nchan  = 13,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&country));

    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    /* Receive Management frames only (Beacons, Probe Responses, NAN Action frames) */
    wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT,
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(wifi_promiscuous_rx_cb));

    ESP_LOGI(TAG, "Wi-Fi passive sniffer initialized (GB ch 1-13)");
    return ESP_OK;
}

esp_err_t wifi_sniffer_set_enabled(bool enable)
{
    esp_err_t err = esp_wifi_set_promiscuous(enable);
    if (err == ESP_OK) {
        atomic_store(&s_rx_enabled, enable);
    }
    return err;
}

esp_err_t wifi_sniffer_set_channel(uint8_t channel)
{
    if (channel < 1 || channel > 13) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    if (err == ESP_OK) {
        atomic_store(&s_current_ch, channel);
    }
    return err;
}

void wifi_sniffer_get_stats(wifi_sniffer_stats_t *out)
{
    if (!out) {
        return;
    }
    out->mgmt_frames_rx      = atomic_load(&s_mgmt_rx);
    out->drone_frames_parsed = atomic_load(&s_parsed_ok);
    out->queue_drops         = atomic_load(&s_queue_drops);
    out->current_channel     = atomic_load(&s_current_ch);
    out->rx_enabled          = atomic_load(&s_rx_enabled);
}
