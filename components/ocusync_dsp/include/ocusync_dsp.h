#ifndef OCUSYNC_DSP_H
#define OCUSYNC_DSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Sample rate assumed by all lag/symbol constants (ESP32 esp-sdr clock mode 0).
 */
#define OCUSYNC_SAMPLE_RATE_HZ      16000000U
#define OCUSYNC_MAX_SAMPLES         16380U

typedef enum {
    OCUSYNC_NONE  = 0,
    OCUSYNC_O2_O3 = 1, /* 15 kHz subcarrier spacing (DJI Mini 3, Air 2S, Mavic 3, ...) */
    OCUSYNC_O4    = 2  /* 30 kHz subcarrier spacing (DJI Flip, Mini 4 Pro, Air 3, ...) */
} ocusync_mode_t;

typedef struct {
    ocusync_mode_t detected;        /* OCUSYNC_NONE, OCUSYNC_O2_O3, or OCUSYNC_O4 */

    /* Folded periodic cyclic-prefix correlation metrics */
    float o2_peak_rho;              /* Max folded normalized CP corr for 15 kHz (0..1) */
    float o2_median_rho;            /* Median folded baseline for 15 kHz */
    float o2_pmr;                   /* Peak-to-median ratio for 15 kHz */

    float o4_peak_rho;              /* Max folded normalized CP corr for 30 kHz (0..1) */
    float o4_median_rho;            /* Median folded baseline for 30 kHz */
    float o4_pmr;                   /* Peak-to-median ratio for 30 kHz */

    float wifi_peak_rho;            /* Peak normalized CP corr at Wi-Fi 802.11g/n lag (51) */
    float ctrl_mean_rho;            /* Mean normalized corr at non-OFDM control lag (733) */

    float dbfs;                     /* Mean AC signal power in dBFS (relative to 512^2) */
    int8_t est_rssi_dbm;            /* Estimated RF RSSI in dBm (using hardware AGC gain) */
    uint8_t agc_gain_code;          /* Raw ESP32 hardware AGC gain code from sample word */
} ocusync_result_t;

/**
 * Human-readable string for detected mode ("O2/O3-15k", "O4-30k", or "none").
 */
const char *ocusync_mode_to_str(ocusync_mode_t mode);

/**
 * Analyze a raw 16 MS/s ESP32 esp-sdr capture buffer (`n` 32-bit words, where
 * bits [9:0] are signed 10-bit I, bits [19:10] are signed 10-bit Q, and
 * bits [27:20] contain hardware AGC gain).
 *
 * NOTE: To avoid allocating an extra 64 KiB buffer on classic ESP32, this
 * function unpacks DC-removed (int16_t I, int16_t Q) in-place into `words`.
 * Do not expect the original packed 10-bit format in `words` after calling.
 *
 * Returns true if an OcuSync 2/3 or OcuSync 4 OFDM burst was detected.
 */
bool ocusync_analyze_esp32_words(uint32_t *words, size_t n, ocusync_result_t *out);

/**
 * Analyze pre-unpacked signed 16-bit I/Q arrays (`i_buf`, `q_buf`, length `n`,
 * scaled around [-512, +511]) at 16 MS/s. Used for host unit tests and reusable
 * with any 16 MS/s SDR frontend.
 */
bool ocusync_analyze_iq16(const int16_t *i_buf,
                          const int16_t *q_buf,
                          size_t n,
                          uint8_t agc_gain_code,
                          ocusync_result_t *out);

#ifdef __cplusplus
}
#endif

#endif /* OCUSYNC_DSP_H */
