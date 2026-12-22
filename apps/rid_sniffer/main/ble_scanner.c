#include "ble_scanner.h"
#include "odid_parser.h"

#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include <stdatomic.h>
#include <string.h>

static const char *TAG = "ble_scanner";

static QueueHandle_t s_frame_queue   = NULL;
static uint8_t       s_own_addr_type = BLE_OWN_ADDR_PUBLIC;
static atomic_bool   s_synced        = false;
static atomic_bool   s_scanning      = false;
static atomic_uint   s_adv_rx        = 0;
static atomic_uint   s_parsed_ok     = 0;
static atomic_uint   s_queue_drops   = 0;

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        atomic_fetch_add(&s_adv_rx, 1);

        if (!s_frame_queue || !event->disc.data || event->disc.length_data == 0) {
            return 0;
        }

        /* NimBLE stores BD_ADDR in little-endian order; reverse to standard big-endian MAC */
        uint8_t mac[6];
        for (int i = 0; i < 6; ++i) {
            mac[i] = event->disc.addr.val[5 - i];
        }

        drone_parsed_frame_t parsed;
        if (odid_parse_ble_adv(event->disc.data,
                               event->disc.length_data,
                               mac,
                               event->disc.rssi,
                               0,
                               &parsed)) {
            atomic_fetch_add(&s_parsed_ok, 1);
            if (xQueueSend(s_frame_queue, &parsed, 0) != pdTRUE) {
                atomic_fetch_add(&s_queue_drops, 1);
            }
        }
        return 0;
    }

    case BLE_GAP_EVENT_DISC_COMPLETE:
        atomic_store(&s_scanning, false);
        return 0;

    default:
        return 0;
    }
}

static void ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE reset (reason=%d)", reason);
    atomic_store(&s_synced, false);
    atomic_store(&s_scanning, false);
}

static void ble_on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_hs_util_ensure_addr failed: %d", rc);
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        s_own_addr_type = BLE_OWN_ADDR_PUBLIC;
    }
    atomic_store(&s_synced, true);
    ESP_LOGI(TAG, "NimBLE synced (passive observer ready)");
}

static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_scanner_init(QueueHandle_t frame_queue)
{
    s_frame_queue = frame_queue;

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        return err;
    }

    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sync_cb  = ble_on_sync;

    nimble_port_freertos_init(ble_host_task);
    return ESP_OK;
}

esp_err_t ble_scanner_start_slice(uint32_t duration_ms)
{
    if (!atomic_load(&s_synced)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (atomic_load(&s_scanning)) {
        return ESP_OK;
    }

    struct ble_gap_disc_params params;
    memset(&params, 0, sizeof(params));
    /*
     * Strictly receive-only passive scan:
     *  - passive = 1           -> never transmits SCAN_REQ
     *  - filter_duplicates = 0 -> required so multi-message ODID BLE packets all arrive
     *  - itvl = 160 (100 ms), window = 128 (80 ms) in 0.625 ms units
     */
    params.passive           = 1;
    params.filter_duplicates = 0;
    params.itvl              = 160;
    params.window            = 128;
    params.filter_policy     = BLE_HCI_SCAN_FILT_NO_WL;
    params.limited           = 0;

    int rc = ble_gap_disc(s_own_addr_type,
                          (int32_t)duration_ms,
                          &params,
                          ble_gap_event_cb,
                          NULL);
    if (rc == 0 || rc == BLE_HS_EALREADY) {
        atomic_store(&s_scanning, true);
        return ESP_OK;
    }

    ESP_LOGW(TAG, "ble_gap_disc failed: rc=%d", rc);
    return ESP_FAIL;
}

void ble_scanner_stop(void)
{
    if (atomic_load(&s_scanning)) {
        ble_gap_disc_cancel();
        atomic_store(&s_scanning, false);
    }
}

void ble_scanner_get_stats(ble_scanner_stats_t *out)
{
    if (!out) {
        return;
    }
    out->adv_frames_rx      = atomic_load(&s_adv_rx);
    out->odid_frames_parsed = atomic_load(&s_parsed_ok);
    out->queue_drops        = atomic_load(&s_queue_drops);
    out->synced             = atomic_load(&s_synced);
    out->scanning           = atomic_load(&s_scanning);
}
