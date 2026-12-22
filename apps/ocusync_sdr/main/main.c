#include "ocusync_dsp.h"
#include "sdr_capture.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

/*
 * Common DJI OcuSync 2 / 3 / 4 centers across 2.4 GHz ISM (half-MHz grid).
 * Each capture at 16 MS/s spans +/-8 MHz, so 15 MHz spacing covers
 * 2391.5 .. 2482.5 MHz seamlessly with zero gaps.
 */
static const uint32_t k_sweep_freqs_khz[] = {
    2399500U,
    2414500U,
    2429500U,
    2444500U,
    2459500U,
    2474500U,
};

#define NUM_SWEEP_FREQS (sizeof(k_sweep_freqs_khz) / sizeof(k_sweep_freqs_khz[0]))
#define LED_ALERT_WINDOW_MS 10000ULL

static atomic_bool s_led_active    = false;
static atomic_int  s_led_rssi      = -90;
static bool        s_verbose_mode  = false;
static int         s_locked_idx    = -1; /* -1 = sweep all; 0..5 = lock single freq */

static uint32_t s_sweeps_done      = 0;
static uint32_t s_captures_ok      = 0;
static uint32_t s_captures_err     = 0;
static uint32_t s_detections_total = 0;
static uint64_t s_last_hit_ms      = 0;
static int8_t   s_last_hit_rssi    = -90;
static uint32_t s_last_freq_khz    = 2429500U;

static uint64_t now_ms(void)
{
    return (uint64_t)(esp_timer_get_time() / 1000LL);
}

static void uart_writeln(const char *s)
{
    uart_write_bytes(UART_NUM_0, s, strlen(s));
    uart_write_bytes(UART_NUM_0, "\r\n", 2);
}

/* ---------- On-board GPIO2 LED status task ---------- */

static void led_write(bool on)
{
#if CONFIG_OCUSYNC_LED_GPIO >= 0
#if CONFIG_OCUSYNC_LED_ACTIVE_HIGH
    gpio_set_level((gpio_num_t)CONFIG_OCUSYNC_LED_GPIO, on ? 1 : 0);
#else
    gpio_set_level((gpio_num_t)CONFIG_OCUSYNC_LED_GPIO, on ? 0 : 1);
#endif
#else
    (void)on;
#endif
}

static uint32_t rssi_to_half_period_ms(int rssi)
{
    if (rssi >= -45) return 60;
    if (rssi <= -85) return 300;
    return (uint32_t)(300 - ((rssi + 85) * 240) / 40);
}

static void led_task(void *arg)
{
    (void)arg;
    bool state = false;
    for (;;) {
        if (atomic_load(&s_led_active)) {
            uint32_t half_ms = rssi_to_half_period_ms(atomic_load(&s_led_rssi));
            state = !state;
            led_write(state);
            vTaskDelay(pdMS_TO_TICKS(half_ms));
        } else {
            led_write(true);
            vTaskDelay(pdMS_TO_TICKS(80));
            led_write(false);
            for (int i = 0; i < 19 && !atomic_load(&s_led_active); ++i) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            state = false;
        }
    }
}

static void led_init(void)
{
#if CONFIG_OCUSYNC_LED_GPIO >= 0
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << CONFIG_OCUSYNC_LED_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    led_write(false);
    xTaskCreate(led_task, "sdr_led", 2048, NULL, 2, NULL);
#endif
}

/* ---------- Serial CLI ---------- */

static char   s_cmd_buf[32];
static size_t s_cmd_len = 0;

static void print_status(uint64_t ts_ms)
{
    bool active = (s_last_hit_ms > 0) && (ts_ms - s_last_hit_ms <= LED_ALERT_WINDOW_MS);
    char line[300];
    snprintf(line, sizeof(line),
             "{\"event\":\"status\",\"timestamp_ms\":%" PRIu64
             ",\"wifi_ch\":%.1f,\"wifi_mgmt\":%" PRIu32
             ",\"ble_adv\":%" PRIu32 ",\"detections\":%" PRIu32
             ",\"active_10s\":%u,\"drops\":%" PRIu32 ",\"verbose\":%s}",
             ts_ms,
             (double)s_last_freq_khz / 1000.0,
             s_captures_ok,
             s_sweeps_done,
             s_detections_total,
             active ? 1U : 0U,
             s_captures_err,
             s_verbose_mode ? "true" : "false");
    uart_writeln(line);
}

static void poll_serial_cli(uint64_t ts_ms)
{
    uint8_t ch = 0;
    while (uart_read_bytes(UART_NUM_0, &ch, 1, 0) > 0) {
        if (ch == '\r' || ch == '\n') {
            if (s_cmd_len == 0) continue;
            s_cmd_buf[s_cmd_len] = '\0';
            s_cmd_len = 0;

            if (strcmp(s_cmd_buf, "s") == 0 || strcmp(s_cmd_buf, "status") == 0) {
                print_status(ts_ms);
            } else if (strcmp(s_cmd_buf, "v") == 0 || strcmp(s_cmd_buf, "verbose") == 0) {
                s_verbose_mode = !s_verbose_mode;
                uart_writeln(s_verbose_mode
                             ? "{\"event\":\"mode\",\"verbose\":true}"
                             : "{\"event\":\"mode\",\"verbose\":false}");
            } else if (strcmp(s_cmd_buf, "j") == 0 || strcmp(s_cmd_buf, "json") == 0) {
                s_verbose_mode = false;
                uart_writeln("{\"event\":\"mode\",\"mode\":\"ndjson\"}");
            } else if (strcmp(s_cmd_buf, "c") == 0 || strcmp(s_cmd_buf, "clear") == 0) {
                s_detections_total = 0;
                s_last_hit_ms = 0;
                atomic_store(&s_led_active, false);
                uart_writeln("{\"event\":\"cleared\"}");
            } else if (strcmp(s_cmd_buf, "a") == 0 || strcmp(s_cmd_buf, "all") == 0) {
                s_locked_idx = -1;
                uart_writeln("{\"event\":\"sweep\",\"locked\":false}");
            } else if (s_cmd_buf[0] >= '0' && s_cmd_buf[0] < (char)('0' + NUM_SWEEP_FREQS) &&
                       s_cmd_buf[1] == '\0') {
                s_locked_idx = s_cmd_buf[0] - '0';
                char msg[96];
                snprintf(msg, sizeof(msg),
                         "{\"event\":\"sweep\",\"locked\":true,\"freq_mhz\":%.1f}",
                         (double)k_sweep_freqs_khz[s_locked_idx] / 1000.0);
                uart_writeln(msg);
            } else if (strcmp(s_cmd_buf, "h") == 0 || strcmp(s_cmd_buf, "help") == 0) {
                uart_writeln(
                    "--- Phase 2 OcuSync SDR Commands (send + Enter) ---\r\n"
                    "  s | status  : Print sweep/capture/detection counters\r\n"
                    "  v | verbose : Toggle live per-channel DSP diagnostics\r\n"
                    "  j | json    : Quiet NDJSON alerts-only mode (default)\r\n"
                    "  0..5        : Lock onto one DJI 2.4 GHz center (0=2399.5 .. 5=2474.5 MHz)\r\n"
                    "  a | all     : Resume full 2.4 GHz sweep\r\n"
                    "  c | clear   : Reset detection counters");
            }
        } else if (isprint(ch) && s_cmd_len + 1 < sizeof(s_cmd_buf)) {
            s_cmd_buf[s_cmd_len++] = (char)tolower(ch);
        }
    }
}

static void emit_detection_ndjson(uint64_t ts_ms,
                                  uint32_t freq_khz,
                                  const ocusync_result_t *res)
{
    double freq_mhz = (double)freq_khz / 1000.0;
    unsigned mhz_int = (unsigned)(freq_khz / 1000U);
    unsigned mhz_frac = (unsigned)((freq_khz % 1000U) / 10U);
    unsigned mode_tag = (res->detected == OCUSYNC_O4) ? 0x04U : 0x02U;

    /* Deterministic synthetic MAC per (mode, freq) so viewer.html groups cleanly */
    char mac_str[20];
    snprintf(mac_str, sizeof(mac_str), "RF:%02X:%02X:%02X:%02X:00",
             (mhz_int / 100U) & 0xFFU,
             (mhz_int % 100U) & 0xFFU,
             mhz_frac & 0xFFU,
             mode_tag);

    float peak = (res->detected == OCUSYNC_O4) ? res->o4_peak_rho : res->o2_peak_rho;
    float pmr  = (res->detected == OCUSYNC_O4) ? res->o4_pmr      : res->o2_pmr;

    char line[420];
    snprintf(line, sizeof(line),
             "{\"timestamp_ms\":%" PRIu64
             ",\"source\":\"ocusync_rf\""
             ",\"mac\":\"%s\""
             ",\"rssi\":%d"
             ",\"channel\":%u"
             ",\"freq_mhz\":%.1f"
             ",\"drone_id\":\"DJI %s @ %.1fMHz\""
             ",\"operator_id\":null"
             ",\"lat\":null,\"lon\":null,\"alt_m\":null,\"speed_mps\":null"
             ",\"pilot_lat\":null,\"pilot_lon\":null"
             ",\"mode\":\"%s\",\"peak_rho\":%.3f,\"pmr\":%.2f,\"dbfs\":%.1f,\"agc\":%u}",
             ts_ms,
             mac_str,
             (int)res->est_rssi_dbm,
             mhz_int,
             freq_mhz,
             ocusync_mode_to_str(res->detected),
             freq_mhz,
             ocusync_mode_to_str(res->detected),
             (double)peak,
             (double)pmr,
             (double)res->dbfs,
             (unsigned)res->agc_gain_code);
    uart_writeln(line);
}

static void emit_verbose_diag(uint64_t ts_ms,
                              uint32_t freq_khz,
                              const ocusync_result_t *res,
                              uint32_t cap_us)
{
    char line[256];
    snprintf(line, sizeof(line),
             "{\"event\":\"diag\",\"t\":%" PRIu64 ",\"f\":%.1f,\"cap_us\":%" PRIu32
             ",\"dbfs\":%.1f,\"agc\":%u,\"rssi\":%d"
             ",\"o2\":[%.3f,%.2f],\"o4\":[%.3f,%.2f],\"wifi\":%.3f,\"ctrl\":%.3f,\"det\":\"%s\"}",
             ts_ms,
             (double)freq_khz / 1000.0,
             cap_us,
             (double)res->dbfs,
             (unsigned)res->agc_gain_code,
             (int)res->est_rssi_dbm,
             (double)res->o2_peak_rho, (double)res->o2_pmr,
             (double)res->o4_peak_rho, (double)res->o4_pmr,
             (double)res->wifi_peak_rho,
             (double)res->ctrl_mean_rho,
             ocusync_mode_to_str(res->detected));
    uart_writeln(line);
}

void app_main(void)
{
    if (!uart_is_driver_installed(UART_NUM_0)) {
        uart_driver_install(UART_NUM_0, 256, 1024, 0, NULL, 0);
    }

    led_init();
    ESP_ERROR_CHECK(sdr_capture_init());

    uart_writeln(
        "{\"event\":\"ready\",\"firmware\":\"ocusync_sdr_phase2\",\"chip\":\"esp32\","
        "\"rx_only\":true,\"sample_rate_hz\":16000000,\"samples\":16380,"
        "\"hint\":\"send 'v' for live RF metrics or 's' for status\"}");

    for (;;) {
        for (size_t i = 0; i < NUM_SWEEP_FREQS; ++i) {
            size_t idx = (s_locked_idx >= 0) ? (size_t)s_locked_idx : i;
            uint32_t freq_khz = k_sweep_freqs_khz[idx];
            s_last_freq_khz = freq_khz;

            if (sdr_capture_tune_khz(freq_khz) != ESP_OK) {
                continue;
            }
            /* Short settle delay for PLL + hardware AGC after retune */
            vTaskDelay(pdMS_TO_TICKS(3));

            int hits_this_freq = 0;
            ocusync_result_t best_res;
            memset(&best_res, 0, sizeof(best_res));
            uint32_t best_cap_us = 0;
            float best_score = -1.0f;

            for (int c = 0; c < CONFIG_OCUSYNC_CAPTURES_PER_FREQ; ++c) {
                uint32_t cap_us = 0;
                uint32_t *words = sdr_capture_acquire_16msps(SDR_MAX_SAMPLES, &cap_us);
                if (!words) {
                    s_captures_err++;
                    continue;
                }
                s_captures_ok++;

                ocusync_result_t res;
                bool hit = ocusync_analyze_esp32_words(words, SDR_MAX_SAMPLES, &res);

                float score = (res.o2_pmr > res.o4_pmr) ? res.o2_pmr : res.o4_pmr;
                if (hit) {
                    hits_this_freq++;
                    score += 100.0f; /* Always prefer an actual hit as the reported best */
                }
                if (score > best_score) {
                    best_score  = score;
                    best_res    = res;
                    best_cap_us = cap_us;
                }

                /* Yield briefly to keep FreeRTOS idle/watchdog happy */
                vTaskDelay(pdMS_TO_TICKS(1));
            }

            uint64_t ts_ms = now_ms();

            if (hits_this_freq >= CONFIG_OCUSYNC_MIN_HITS_CONFIRM && best_res.detected != OCUSYNC_NONE) {
                s_detections_total++;
                s_last_hit_ms   = ts_ms;
                s_last_hit_rssi = best_res.est_rssi_dbm;
                atomic_store(&s_led_rssi, (int)s_last_hit_rssi);
                atomic_store(&s_led_active, true);
                emit_detection_ndjson(ts_ms, freq_khz, &best_res);
            } else if (s_last_hit_ms > 0 && (ts_ms - s_last_hit_ms) > LED_ALERT_WINDOW_MS) {
                atomic_store(&s_led_active, false);
            }

            if (s_verbose_mode && best_score >= 0.0f) {
                emit_verbose_diag(ts_ms, freq_khz, &best_res, best_cap_us);
            }

            poll_serial_cli(ts_ms);

            if (s_locked_idx >= 0) {
                break;
            }
        }
        s_sweeps_done++;
    }
}
