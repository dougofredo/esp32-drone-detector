#include "ble_scanner.h"
#include "drone_tracker.h"
#include "led_status.h"
#include "odid_parser.h"
#include "serial_cli.h"
#include "wifi_sniffer.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define FRAME_QUEUE_DEPTH     32
#define TABLE_REFRESH_MS      2000U

static QueueHandle_t        s_frame_queue = NULL;
static drone_tracker_t      s_tracker;
static uint64_t             s_last_emit_ms[DRONE_TRACKER_MAX_ENTRIES];
static uint32_t             s_last_emit_fields[DRONE_TRACKER_MAX_ENTRIES];
static serial_output_mode_t s_output_mode = SERIAL_MODE_NDJSON;

static uint64_t now_ms(void)
{
    return (uint64_t)(esp_timer_get_time() / 1000LL);
}

static void print_status_line(uint64_t ts_ms)
{
    wifi_sniffer_stats_t ws;
    ble_scanner_stats_t  bs;
    wifi_sniffer_get_stats(&ws);
    ble_scanner_get_stats(&bs);

    int8_t strongest = -127;
    size_t active = drone_tracker_active_stats(&s_tracker, ts_ms, DRONE_ACTIVE_WINDOW_MS, &strongest);

    char line[320];
    if (s_output_mode == SERIAL_MODE_NDJSON) {
        snprintf(line, sizeof(line),
                 "{\"event\":\"status\",\"timestamp_ms\":%" PRIu64
                 ",\"wifi_ch\":%u,\"wifi_mgmt\":%" PRIu32 ",\"wifi_drones\":%" PRIu32
                 ",\"ble_adv\":%" PRIu32 ",\"ble_drones\":%" PRIu32
                 ",\"active_10s\":%u,\"drops\":%" PRIu32 "}",
                 ts_ms,
                 (unsigned)ws.current_channel,
                 ws.mgmt_frames_rx,
                 ws.drone_frames_parsed,
                 bs.adv_frames_rx,
                 bs.odid_frames_parsed,
                 (unsigned)active,
                 ws.queue_drops + bs.queue_drops);
    } else {
        snprintf(line, sizeof(line),
                 "\r\n[STATUS] uptime=%" PRIu64 "s | Wi-Fi ch=%u mgmt=%" PRIu32
                 " drones=%" PRIu32 " | BLE synced=%d adv=%" PRIu32 " drones=%" PRIu32
                 " | active(10s)=%u | drops=%" PRIu32,
                 ts_ms / 1000U,
                 (unsigned)ws.current_channel,
                 ws.mgmt_frames_rx,
                 ws.drone_frames_parsed,
                 bs.synced ? 1 : 0,
                 bs.adv_frames_rx,
                 bs.odid_frames_parsed,
                 (unsigned)active,
                 ws.queue_drops + bs.queue_drops);
    }
    serial_cli_writeln(line);
}

static void print_summary_table(uint64_t ts_ms)
{
    static char table_buf[2048];
    int len = drone_tracker_format_table(&s_tracker, ts_ms, table_buf, sizeof(table_buf));
    if (len > 0) {
        serial_cli_write(table_buf, (size_t)len);
    }
}

static void handle_serial_commands(uint64_t ts_ms)
{
    serial_cmd_t cmd = serial_cli_poll_cmd();
    switch (cmd) {
    case SERIAL_CMD_MODE_JSON:
        s_output_mode = SERIAL_MODE_NDJSON;
        serial_cli_writeln("{\"event\":\"mode\",\"mode\":\"ndjson\"}");
        break;
    case SERIAL_CMD_MODE_TABLE:
        s_output_mode = SERIAL_MODE_TABLE;
        serial_cli_writeln("\r\n[MODE] Human-readable summary table (type 'j' + Enter for NDJSON)");
        print_summary_table(ts_ms);
        break;
    case SERIAL_CMD_PRINT_TABLE:
        print_summary_table(ts_ms);
        break;
    case SERIAL_CMD_STATUS:
        print_status_line(ts_ms);
        break;
    case SERIAL_CMD_CLEAR:
        drone_tracker_clear(&s_tracker);
        memset(s_last_emit_ms, 0, sizeof(s_last_emit_ms));
        memset(s_last_emit_fields, 0, sizeof(s_last_emit_fields));
        if (s_output_mode == SERIAL_MODE_NDJSON) {
            serial_cli_writeln("{\"event\":\"cleared\"}");
        } else {
            serial_cli_writeln("\r\n[CLEARED] Drone table reset.");
        }
        break;
    case SERIAL_CMD_HELP:
        serial_cli_print_help();
        break;
    default:
        break;
    }
}

/**
 * Consumer task: drains parsed Wi-Fi & BLE frames, maintains drone state,
 * streams NDJSON / summary table over CH340 UART0, and drives GPIO2 LED alerts.
 */
static void tracker_task(void *arg)
{
    (void)arg;
    drone_parsed_frame_t frame;
    char json_buf[512];

    uint64_t last_prune_ms = 0;
    uint64_t last_table_ms = 0;
    uint64_t last_led_ms   = 0;

    for (;;) {
        bool got_frame = (xQueueReceive(s_frame_queue, &frame, pdMS_TO_TICKS(100)) == pdTRUE);
        uint64_t ts_ms = now_ms();

        if (got_frame) {
            const drone_entry_t *entry = drone_tracker_update(&s_tracker, &frame, ts_ms);
            if (entry && s_output_mode == SERIAL_MODE_NDJSON) {
                size_t idx = (size_t)(entry - s_tracker.entries);
                bool new_fields = (idx < DRONE_TRACKER_MAX_ENTRIES) &&
                                  ((entry->valid_fields & ~s_last_emit_fields[idx]) != 0);
                bool throttle_elapsed = (idx < DRONE_TRACKER_MAX_ENTRIES) &&
                                        (s_last_emit_ms[idx] == 0 ||
                                         ts_ms - s_last_emit_ms[idx] >= CONFIG_RID_EMIT_THROTTLE_MS);

                if (entry->packet_count == 1 || new_fields || throttle_elapsed) {
                    int n = drone_entry_to_ndjson(entry, ts_ms, json_buf, sizeof(json_buf));
                    if (n > 0) {
                        serial_cli_writeln(json_buf);
                        if (idx < DRONE_TRACKER_MAX_ENTRIES) {
                            s_last_emit_ms[idx]     = ts_ms;
                            s_last_emit_fields[idx] = entry->valid_fields;
                        }
                    }
                }
            }
        }

        handle_serial_commands(ts_ms);

        /* Update GPIO2 LED alert state every 250 ms (or immediately on new detection) */
        if (got_frame || (ts_ms - last_led_ms >= 250U)) {
            int8_t strongest = -127;
            size_t active = drone_tracker_active_stats(&s_tracker,
                                                       ts_ms,
                                                       DRONE_ACTIVE_WINDOW_MS,
                                                       &strongest);
            led_status_set(active > 0, strongest);
            last_led_ms = ts_ms;
        }

        /* Auto-refresh table in human-readable mode */
        if (s_output_mode == SERIAL_MODE_TABLE && (ts_ms - last_table_ms >= TABLE_REFRESH_MS)) {
            print_summary_table(ts_ms);
            last_table_ms = ts_ms;
        }

        /* Evict drones unheard for >60 s */
        if (ts_ms - last_prune_ms >= 5000U) {
            drone_tracker_prune(&s_tracker, ts_ms, DRONE_DEFAULT_EXPIRE_MS);
            last_prune_ms = ts_ms;
        }
    }
}

/**
 * Radio time-slicer task for classic ESP32 single 2.4 GHz radio:
 *  - Sweeps Wi-Fi channels 1..13 with priority dwell on channel 6 (ASTM F3411 RID).
 *  - Every CONFIG_RID_BLE_EVERY_N_CH channels, cleanly pauses Wi-Fi promiscuous RX
 *    and runs a passive NimBLE observer scan slice for CONFIG_RID_BLE_SLICE_MS.
 */
static void radio_scheduler_task(void *arg)
{
    (void)arg;
    /*
     * Channel order hits common 2.4 GHz / Remote ID channels (6, 1, 11) early,
     * then covers every UK/CE channel 1..13.
     */
    static const uint8_t k_channels[13] = {
        6, 1, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13
    };

    size_t ch_idx = 0;
    uint8_t wifi_slices_since_ble = 0;

    wifi_sniffer_set_enabled(true);

    for (;;) {
        uint8_t ch = k_channels[ch_idx];
        ch_idx = (ch_idx + 1U) % 13U;

        wifi_sniffer_set_channel(ch);

        uint32_t dwell_ms = (uint32_t)CONFIG_RID_WIFI_DWELL_MS;
        if (ch == 6) {
            dwell_ms *= (uint32_t)CONFIG_RID_WIFI_CH6_MULT;
        }
        vTaskDelay(pdMS_TO_TICKS(dwell_ms));

        wifi_slices_since_ble++;
        if (wifi_slices_since_ble >= CONFIG_RID_BLE_EVERY_N_CH) {
            wifi_slices_since_ble = 0;

            /* Yield radio cleanly to passive BLE observer slice */
            wifi_sniffer_set_enabled(false);
            vTaskDelay(pdMS_TO_TICKS(15));

            if (ble_scanner_start_slice(CONFIG_RID_BLE_SLICE_MS) == ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(CONFIG_RID_BLE_SLICE_MS + 20U));
                ble_scanner_stop();
            }

            vTaskDelay(pdMS_TO_TICKS(15));
            wifi_sniffer_set_enabled(true);
        }
    }
}

void app_main(void)
{
    /* NVS is required by ESP-IDF Wi-Fi/BT PHY calibration */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    drone_tracker_init(&s_tracker);
    memset(s_last_emit_ms, 0, sizeof(s_last_emit_ms));
    memset(s_last_emit_fields, 0, sizeof(s_last_emit_fields));

    serial_cli_init();
    led_status_init();

    s_frame_queue = xQueueCreate(FRAME_QUEUE_DEPTH, sizeof(drone_parsed_frame_t));
    configASSERT(s_frame_queue != NULL);

    ESP_ERROR_CHECK(wifi_sniffer_init(s_frame_queue));
    ESP_ERROR_CHECK(ble_scanner_init(s_frame_queue));

    /* Emit a clean NDJSON startup event so tools/viewer.html knows the board is live */
    serial_cli_writeln(
        "{\"event\":\"ready\",\"firmware\":\"rid_sniffer_phase1\",\"chip\":\"esp32\","
        "\"rx_only\":true,\"mode\":\"ndjson\",\"hint\":\"send 'h' + Enter for commands\"}");

    xTaskCreate(tracker_task, "drone_tracker", 4096, NULL, 5, NULL);
    xTaskCreate(radio_scheduler_task, "radio_sched", 3072, NULL, 4, NULL);
}
