/*
 * Classic ESP32 (ESP-WROOM-32D) strictly receive-only 16 MS/s raw I/Q capture,
 * adapted from ESPARGOS/esp-sdr (main/targets/esp32/receiver.c).
 */
#include "sdr_capture.h"

#include "rx_lo.h"
#include "rx_recalibration.h"

#include "esp_event.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/dport_access.h"
#include "soc/dport_reg.h"
#include "soc/rtc.h"
#include "soc/soc.h"

/* Reserve 64 KiB SRAM bank (0x3ffe8000..0x3fff8000) exclusively for RF dump DMA */
SOC_RESERVE_MEMORY_REGION(0x3ffe8000, 0x3fff8000, esp32_rf_dump);

#define DUMP_CTRL    0x60033d90u
#define DUMP_STATUS  0x60033d94u
#define DUMP_BYTES   0x60033dc4u
#define RX_GAIN      0x3ff5c02cu
#define ADC_CTRL     0x3ff460a0u
#define ADC_ON_FORCE (BIT(9) | BIT(8))

#define CAPACITY     16384u
#define SENTINEL     0xa55aa55au

static uint32_t *const s_samples = (uint32_t *)0x3ffe8000u;

extern void rom_pbus_workmode(void);
extern void rom_pbus_xpd_rx_on(int);
extern void rom_pbus_xpd_tx_off(void);
extern void rom_set_rxclk_en(int);
extern void set_chanfreq(unsigned mhz, unsigned mode);
extern void rom_set_rf_freq_offset(unsigned crystal, unsigned mhz, int offset);

static uint32_t s_tuned_khz      = 0;
static unsigned s_calibrated_mhz = 0;

static void apply_hw_agc(void)
{
    /* Use ESP32 hardware AGC so strong nearby drones don't clip and distant ones get full gain */
    REG_CLR_BIT(RX_GAIN, BIT(23));
}

static void prepare_rx_path(unsigned mhz)
{
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off(); /* Strictly receive-only: TX powered off */
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    apply_hw_agc();
    if (rx_lo_select(rx_lo_plan(mhz).alternate)) {
        esp_rom_delay_us(3000);
    }
}

esp_err_t sdr_capture_tune_khz(uint32_t freq_khz)
{
    if (freq_khz < 2380000U || freq_khz > 2500000U) {
        return ESP_ERR_INVALID_ARG;
    }

    unsigned base_mhz   = (unsigned)(freq_khz / 1000U);
    int      offset_khz = (int)(freq_khz % 1000U);

    /*
     * Only run RX DC recalibration when stale or moving >20 MHz away from the
     * last calibrated frequency (keeps 2.4 GHz band sweeps super fast while
     * maintaining clean DC offset cancellation!).
     */
    int diff_mhz = (int)base_mhz - (int)s_calibrated_mhz;
    if (diff_mhz < 0) diff_mhz = -diff_mhz;

    if (s_calibrated_mhz == 0 || diff_mhz >= 30 || rx_recalibration_stale()) {
        rx_recalibrate(base_mhz);
        s_calibrated_mhz = base_mhz;
    }

    rx_lo_select(false);

    bool is_std_ch = (offset_khz == 0) &&
                     (((base_mhz >= 2412U && base_mhz <= 2472U) && ((base_mhz - 2412U) % 5U == 0U)) ||
                      base_mhz == 2484U);

    set_chanfreq(is_std_ch ? base_mhz : 2412U, 0);

    if (!is_std_ch) {
        unsigned xtal = rtc_clk_xtal_freq_get();
        unsigned cap  = ram_chip_i2c_readReg(0x62, 1, 0);
        ram_chip_i2c_writeReg(0x62, 1, 0, cap & ~0x80u);
        /* ESP32 ROM expects fractional offset in 1/1024 MHz units (e.g. 500 kHz -> 512) */
        int offset_1024 = (offset_khz * 1024 + 500) / 1000;
        rom_set_rf_freq_offset(xtal == 26 ? 1 : xtal == 24 ? 2 : 0, base_mhz, offset_1024);
    }

    prepare_rx_path(base_mhz);
    s_tuned_khz = freq_khz;
    return ESP_OK;
}

esp_err_t sdr_capture_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));

    /* Initial receive-only calibration & tune to middle of 2.4 GHz ISM band */
    return sdr_capture_tune_khz(2429500U);
}

uint32_t *sdr_capture_acquire_16msps(size_t n, uint32_t *elapsed_us_out)
{
    if (n < 256U || n > SDR_MAX_SAMPLES) {
        return NULL;
    }

    if (rx_recalibration_stale() && s_tuned_khz != 0) {
        sdr_capture_tune_khz(s_tuned_khz);
    }

    REG_WRITE(DUMP_CTRL, 0);
    /* Write sentinels at start and end boundaries for fast capture integrity verification */
    s_samples[0] = SENTINEL;
    s_samples[n - 1U] = SENTINEL;
    s_samples[n] = SENTINEL;

    uint32_t adc_on = DPORT_REG_READ(ADC_CTRL) & ADC_ON_FORCE;
    DPORT_REG_WRITE(ADC_CTRL, DPORT_REG_READ(ADC_CTRL) | ADC_ON_FORCE);
    esp_rom_delay_us(2);

    uint32_t owner       = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG);
    uint32_t byte_select = REG_READ(DUMP_BYTES);

    /* Mode 3 exposes full 64 KiB capture aperture (0x3ffe8000..0x3fff8000) to MAC dump */
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG,
                    (owner & ~DPORT_MAC_DUMP_MODE_M) | (3U << DPORT_MAC_DUMP_MODE_S));
    REG_WRITE(DUMP_BYTES, 0x03020100U);

    /* Clock selector 0 = 16 MS/s -> BIT(16) set, source = 0 */
    uint32_t ctrl = (uint32_t)n | BIT(16);
    REG_WRITE(DUMP_CTRL, ctrl | BIT(31));

    int64_t start = esp_timer_get_time();
    REG_SET_BIT(DUMP_CTRL, BIT(19));
    REG_CLR_BIT(DUMP_CTRL, BIT(19));

    while (!(REG_READ(DUMP_CTRL) & BIT(18)) && (esp_timer_get_time() - start) < 20000LL) {
        /* ~1.024 ms hardware DMA capture at 16 MS/s */
    }

    uint32_t result  = REG_READ(DUMP_CTRL);
    uint32_t status  = REG_READ(DUMP_STATUS);
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - start);

    REG_WRITE(DUMP_CTRL, 0);
    esp_rom_delay_us(10);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, owner);
    REG_WRITE(DUMP_BYTES, byte_select);
    DPORT_REG_WRITE(ADC_CTRL, (DPORT_REG_READ(ADC_CTRL) & ~ADC_ON_FORCE) | adc_on);

    if (!(result & BIT(18)) || (status & 0x7FFFU) != (uint32_t)n) {
        return NULL;
    }
    if (s_samples[0] == SENTINEL || s_samples[n - 1U] == SENTINEL || s_samples[n] != SENTINEL) {
        return NULL;
    }

    if (elapsed_us_out) {
        *elapsed_us_out = elapsed;
    }
    return s_samples;
}
