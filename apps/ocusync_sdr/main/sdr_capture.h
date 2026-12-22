#ifndef SDR_CAPTURE_H
#define SDR_CAPTURE_H

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SDR_MAX_SAMPLES 16380U

/**
 * Initialize classic ESP32 Wi-Fi/PHY hardware in strictly receive-only SDR mode
 * (using ESPARGOS/esp-sdr's undocumented 64 KiB baseband I/Q dump aperture).
 */
esp_err_t sdr_capture_init(void);

/**
 * Tune the 2.4 GHz receive LO to `freq_khz` (e.g. 2429500 for 2429.5 MHz),
 * with strictly receive-only RX DC recalibration when switching bands.
 */
esp_err_t sdr_capture_tune_khz(uint32_t freq_khz);

/**
 * Acquire `n` raw 10-bit signed I/Q samples (packed in 32-bit words) at
 * 16 MS/s (clock selector 0; 16,380 samples = ~1.024 ms).
 *
 * Returns pointer to the reserved 64 KiB capture buffer on success, or NULL
 * on timeout/memory error.
 */
uint32_t *sdr_capture_acquire_16msps(size_t n, uint32_t *elapsed_us_out);

#endif /* SDR_CAPTURE_H */
