#include "ocusync_dsp.h"

#include <math.h>
#include <string.h>

/*
 * OFDM Cyclic-Prefix Autocorrelation Parameters at fs = 16,000,000 Hz:
 *
 * 1) DJI OcuSync 2.0 / 3.0 (15 kHz subcarrier spacing, LTE-like):
 *    - Useful symbol length N_u = 16e6 / 15e3 = 1066.667 samples -> lag = 1067
 *    - Normal CP length = 4.6875 us = 75 samples -> sliding window W = 68
 *    - Full symbol period T_sym = (1/15k) * (2048+144)/2048 = 71.354 us
 *      = 1141.667 samples (exact integer ratio: 3425 / 3)
 *
 * 2) DJI OcuSync 4.0 (30 kHz subcarrier spacing, 5G-NR-like):
 *    - Useful symbol length N_u = 16e6 / 30e3 = 533.333 samples -> lag = 533
 *    - Normal CP length = 2.34375 us = 37.5 samples -> sliding window W = 34
 *    - Full symbol period T_sym = 35.677 us
 *      = 570.833 samples (exact integer ratio: 3425 / 6)
 *
 * 3) Wi-Fi 802.11a/g/n veto (312.5 kHz spacing):
 *    - N_u = 16e6 / 312.5e3 = 51.2 samples -> lag = 51, CP = 0.8 us = 12.8 -> W = 12
 *    - T_sym = 4.0 us = 64 samples
 *
 * 4) Control lag (rejects CW tones, BLE GFSK, and residual DC):
 *    - lag = 733 (prime; non-multiple of 51.2, 64, 204.8, 533.3, 1066.7)
 */

#define O2_LAG          1067U
#define O2_WIN          68U
#define O2_FOLD_BINS    1142U  /* ceil(1141.667) */

#define O4_LAG          533U
#define O4_WIN          34U
#define O4_FOLD_BINS    571U   /* ceil(570.833) */

#define WIFI_LAG        51U
#define WIFI_WIN        12U
#define WIFI_FOLD_BINS  64U

#define CTRL_LAG        733U
#define CTRL_WIN        48U

/* Detection thresholds (validated against synthetic O2/O4/Wi-Fi/BLE/CW/AWGN tests) */
#define MIN_SIGNAL_DBFS       (-46.0f) /* Reject pure quiet ADC thermal floor */
#define MAX_CTRL_RHO          (0.32f)  /* Reject narrowband CW / BLE GFSK */
#define O2_MIN_PEAK_RHO       (0.24f)
#define O2_MIN_PMR            (2.10f)
#define O4_MIN_PEAK_RHO       (0.22f)
#define O4_MIN_PMR            (2.25f)

/* Reusable static fold accumulators (~9 KiB total, keeps stack small on ESP32) */
static float    s_fold_sum[O2_FOLD_BINS];
static uint16_t s_fold_cnt[O2_FOLD_BINS];

/* Circular ring buffer for sliding-window complex products & power */
#define MAX_WIN 80U
typedef struct {
    int32_t re[MAX_WIN];
    int32_t im[MAX_WIN];
    int32_t p1[MAX_WIN];
    int32_t p2[MAX_WIN];
} slide_ring_t;

static slide_ring_t s_ring;

const char *ocusync_mode_to_str(ocusync_mode_t mode)
{
    switch (mode) {
    case OCUSYNC_O2_O3: return "O2/O3-15k";
    case OCUSYNC_O4:    return "O4-30k";
    default:            return "none";
    }
}

/**
 * Compute approximate median of a small non-negative float array using a
 * 64-bin histogram on [0, 1] (O(M), zero heap, zero qsort recursion).
 */
static float fast_median_01(const float *vals, size_t count)
{
    uint16_t hist[64];
    memset(hist, 0, sizeof(hist));

    size_t valid = 0;
    for (size_t i = 0; i < count; ++i) {
        float v = vals[i];
        if (v < 0.0f) continue;
        int bin = (int)(v * 63.0f);
        if (bin < 0) bin = 0;
        if (bin > 63) bin = 63;
        hist[bin]++;
        valid++;
    }
    if (valid == 0) {
        return 0.0f;
    }

    size_t target = valid / 2U;
    size_t acc = 0;
    for (int b = 0; b < 64; ++b) {
        acc += hist[b];
        if (acc >= target) {
            return ((float)b + 0.5f) / 64.0f;
        }
    }
    return 1.0f;
}

typedef struct {
    float peak_rho;
    float median_rho;
    float pmr;
    float mean_rho;
} cp_fold_metrics_t;

/**
 * Run sliding-window normalized CP autocorrelation for lag `lag` and window `win`,
 * folding instantaneous |rho[n]| modulo rational symbol period `sym_num / sym_den`
 * into `fold_bins` phase bins.
 *
 * Uses exact integer arithmetic inside the per-sample loop for high speed on ESP32.
 */
static void compute_folded_cp(const int16_t *i_buf,
                              const int16_t *q_buf,
                              size_t n,
                              size_t lag,
                              size_t win,
                              uint32_t sym_num,
                              uint32_t sym_den,
                              size_t fold_bins,
                              cp_fold_metrics_t *out)
{
    memset(out, 0, sizeof(*out));
    if (n <= lag + win + 16U || win > MAX_WIN || fold_bins > O2_FOLD_BINS) {
        return;
    }

    memset(s_fold_sum, 0, fold_bins * sizeof(float));
    memset(s_fold_cnt, 0, fold_bins * sizeof(uint16_t));
    memset(&s_ring, 0, sizeof(s_ring));

    int64_t sum_re = 0;
    int64_t sum_im = 0;
    int64_t sum_p1 = 0;
    int64_t sum_p2 = 0;

    size_t ring_idx = 0;
    uint32_t phase_num = 0; /* exact rational accumulator modulo sym_num */

    double total_rho = 0.0;
    size_t total_cnt = 0;

    for (size_t idx = lag; idx < n; ++idx) {
        int32_t i1 = i_buf[idx];
        int32_t q1 = q_buf[idx];
        int32_t i2 = i_buf[idx - lag];
        int32_t q2 = q_buf[idx - lag];

        /* x[idx] * conj(x[idx - lag]) */
        int32_t re = i1 * i2 + q1 * q2;
        int32_t im = q1 * i2 - i1 * q2;
        int32_t p1 = i1 * i1 + q1 * q1;
        int32_t p2 = i2 * i2 + q2 * q2;

        sum_re += re - s_ring.re[ring_idx];
        sum_im += im - s_ring.im[ring_idx];
        sum_p1 += p1 - s_ring.p1[ring_idx];
        sum_p2 += p2 - s_ring.p2[ring_idx];

        s_ring.re[ring_idx] = re;
        s_ring.im[ring_idx] = im;
        s_ring.p1[ring_idx] = p1;
        s_ring.p2[ring_idx] = p2;

        ring_idx++;
        if (ring_idx == win) {
            ring_idx = 0;
        }

        if (idx >= lag + win) {
            /* Normalized magnitude: |C| / (0.5 * (E1 + E2)) — fast & bounded in [0, 1] */
            int64_t avg_e = (sum_p1 + sum_p2) >> 1;
            float rho = 0.0f;
            if (avg_e > (int64_t)(win * 8U)) {
                float fre = (float)sum_re;
                float fim = (float)sum_im;
                float mag = sqrtf(fre * fre + fim * fim);
                rho = mag / (float)avg_e;
                if (rho > 1.0f) rho = 1.0f;
            }

            size_t bin = (size_t)(phase_num / sym_den);
            if (bin >= fold_bins) {
                bin = fold_bins - 1U;
            }
            s_fold_sum[bin] += rho;
            s_fold_cnt[bin]++;
            total_rho += (double)rho;
            total_cnt++;

            phase_num += sym_den;
            if (phase_num >= sym_num) {
                phase_num -= sym_num;
            }
        }
    }

    if (total_cnt == 0) {
        return;
    }

    out->mean_rho = (float)(total_rho / (double)total_cnt);

    float peak = 0.0f;
    for (size_t b = 0; b < fold_bins; ++b) {
        if (s_fold_cnt[b] > 0) {
            float avg = s_fold_sum[b] / (float)s_fold_cnt[b];
            s_fold_sum[b] = avg;
            if (avg > peak) {
                peak = avg;
            }
        } else {
            s_fold_sum[b] = -1.0f;
        }
    }

    /* Smooth adjacent bins slightly (2-bin average) to handle fractional lag jitter */
    float smooth_peak = 0.0f;
    for (size_t b = 0; b < fold_bins; ++b) {
        size_t b_next = (b + 1U < fold_bins) ? (b + 1U) : 0U;
        if (s_fold_sum[b] >= 0.0f && s_fold_sum[b_next] >= 0.0f) {
            float v = 0.5f * (s_fold_sum[b] + s_fold_sum[b_next]);
            if (v > smooth_peak) {
                smooth_peak = v;
            }
        }
    }

    float median = fast_median_01(s_fold_sum, fold_bins);
    if (median < 0.02f) {
        median = 0.02f;
    }

    out->peak_rho   = (smooth_peak > 0.0f) ? smooth_peak : peak;
    out->median_rho = median;
    out->pmr        = out->peak_rho / median;
}

/**
 * Fast control-lag mean correlation (checks if signal is narrowband CW/BLE
 * which stays highly correlated at an arbitrary non-OFDM lag).
 */
static float compute_ctrl_mean_rho(const int16_t *i_buf,
                                   const int16_t *q_buf,
                                   size_t n,
                                   size_t lag,
                                   size_t win)
{
    if (n <= lag + win + 16U || win > MAX_WIN) {
        return 0.0f;
    }

    /* Strided evaluation across 32 windows is plenty to detect CW/BLE tones */
    size_t step = (n - lag - win) / 32U;
    if (step < win) {
        step = win;
    }

    double rho_sum = 0.0;
    size_t count = 0;

    for (size_t start = lag; start + win <= n; start += step) {
        int64_t sum_re = 0, sum_im = 0, sum_p1 = 0, sum_p2 = 0;
        for (size_t k = 0; k < win; ++k) {
            size_t idx = start + k;
            int32_t i1 = i_buf[idx];
            int32_t q1 = q_buf[idx];
            int32_t i2 = i_buf[idx - lag];
            int32_t q2 = q_buf[idx - lag];
            sum_re += i1 * i2 + q1 * q2;
            sum_im += q1 * i2 - i1 * q2;
            sum_p1 += i1 * i1 + q1 * q1;
            sum_p2 += i2 * i2 + q2 * q2;
        }
        int64_t avg_e = (sum_p1 + sum_p2) >> 1;
        if (avg_e > (int64_t)(win * 8U)) {
            float mag = sqrtf((float)sum_re * (float)sum_re + (float)sum_im * (float)sum_im);
            float rho = mag / (float)avg_e;
            if (rho > 1.0f) rho = 1.0f;
            rho_sum += (double)rho;
            count++;
        }
    }

    return (count > 0) ? (float)(rho_sum / (double)count) : 0.0f;
}

static bool classify_results(ocusync_result_t *out)
{
    out->detected = OCUSYNC_NONE;

    /* 1. Reject quiet noise floor */
    if (out->dbfs < MIN_SIGNAL_DBFS) {
        return false;
    }

    /* 2. Reject narrowband CW tones / BLE GFSK / uncancelled LO leakage */
    if (out->ctrl_mean_rho > MAX_CTRL_RHO) {
        return false;
    }

    bool o2_hit = (out->o2_peak_rho >= O2_MIN_PEAK_RHO) &&
                  (out->o2_pmr >= O2_MIN_PMR) &&
                  (out->o2_peak_rho > out->ctrl_mean_rho * 1.8f);

    bool o4_hit = (out->o4_peak_rho >= O4_MIN_PEAK_RHO) &&
                  (out->o4_pmr >= O4_MIN_PMR) &&
                  (out->o4_peak_rho > out->ctrl_mean_rho * 1.8f);

    /* 3. Wi-Fi 802.11g/n veto: if strong Wi-Fi CP dominates both OcuSync lags, reject */
    if (out->wifi_peak_rho > 0.50f &&
        out->wifi_peak_rho > out->o2_peak_rho * 1.35f &&
        out->wifi_peak_rho > out->o4_peak_rho * 1.35f) {
        return false;
    }

    if (o2_hit && o4_hit) {
        /* Pick the mode with stronger peak-to-median excess */
        float o2_score = out->o2_pmr * out->o2_peak_rho;
        float o4_score = out->o4_pmr * out->o4_peak_rho;
        out->detected = (o2_score >= o4_score) ? OCUSYNC_O2_O3 : OCUSYNC_O4;
        return true;
    }
    if (o2_hit) {
        out->detected = OCUSYNC_O2_O3;
        return true;
    }
    if (o4_hit) {
        out->detected = OCUSYNC_O4;
        return true;
    }

    return false;
}

static int8_t estimate_rssi_dbm(float dbfs, uint8_t agc_gain_code)
{
    /*
     * Approximate RF input power for ESP32 RX frontend:
     * With hardware AGC active, gain_code is roughly in 1 dB steps (0..75).
     * Full-scale ADC (~0 dBFS) at 0 dB gain corresponds to roughly -18 dBm.
     */
    float est = -18.0f + dbfs - (float)agc_gain_code;
    if (est > -15.0f) est = -15.0f;
    if (est < -110.0f) est = -110.0f;
    return (int8_t)lroundf(est);
}

bool ocusync_analyze_iq16(const int16_t *i_buf,
                          const int16_t *q_buf,
                          size_t n,
                          uint8_t agc_gain_code,
                          ocusync_result_t *out)
{
    if (!i_buf || !q_buf || !out || n < 2400U) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->agc_gain_code = agc_gain_code;

    /* Compute AC signal power (assuming caller already removed DC, or measure variance) */
    int64_t sum_i = 0, sum_q = 0;
    for (size_t k = 0; k < n; ++k) {
        sum_i += i_buf[k];
        sum_q += q_buf[k];
    }
    float mean_i = (float)sum_i / (float)n;
    float mean_q = (float)sum_q / (float)n;

    double pwr_sum = 0.0;
    for (size_t k = 0; k < n; ++k) {
        float di = (float)i_buf[k] - mean_i;
        float dq = (float)q_buf[k] - mean_q;
        pwr_sum += (double)(di * di + dq * dq);
    }
    double mean_pwr = pwr_sum / (double)n;
    /* Full-scale complex power for 10-bit signed [-512..+511] is 512^2 = 262144 */
    out->dbfs = (mean_pwr > 1e-6) ? (float)(10.0 * log10(mean_pwr / 262144.0)) : -99.0f;
    out->est_rssi_dbm = estimate_rssi_dbm(out->dbfs, agc_gain_code);

    if (out->dbfs < MIN_SIGNAL_DBFS) {
        return false;
    }

    /* 1. Control lag (fast narrowband CW / BLE rejection) */
    out->ctrl_mean_rho = compute_ctrl_mean_rho(i_buf, q_buf, n, CTRL_LAG, CTRL_WIN);
    if (out->ctrl_mean_rho > MAX_CTRL_RHO) {
        return false;
    }

    /* 2. OcuSync 2/3 (15 kHz: T_sym = 3425 / 3 = 1141.667 samples) */
    cp_fold_metrics_t m_o2;
    compute_folded_cp(i_buf, q_buf, n, O2_LAG, O2_WIN, 3425U, 3U, O2_FOLD_BINS, &m_o2);
    out->o2_peak_rho   = m_o2.peak_rho;
    out->o2_median_rho = m_o2.median_rho;
    out->o2_pmr        = m_o2.pmr;

    /* 3. OcuSync 4 (30 kHz: T_sym = 3425 / 6 = 570.833 samples) */
    cp_fold_metrics_t m_o4;
    compute_folded_cp(i_buf, q_buf, n, O4_LAG, O4_WIN, 3425U, 6U, O4_FOLD_BINS, &m_o4);
    out->o4_peak_rho   = m_o4.peak_rho;
    out->o4_median_rho = m_o4.median_rho;
    out->o4_pmr        = m_o4.pmr;

    /* 4. Wi-Fi 802.11g/n veto check (312.5 kHz: T_sym = 64 samples) */
    cp_fold_metrics_t m_wifi;
    compute_folded_cp(i_buf, q_buf, n, WIFI_LAG, WIFI_WIN, 64U, 1U, WIFI_FOLD_BINS, &m_wifi);
    out->wifi_peak_rho = m_wifi.peak_rho;

    return classify_results(out);
}

/*
 * Fast ESP32 in-place word analyzer:
 * Unpacks 10-bit signed I/Q from ESP32 esp-sdr 32-bit dump words directly
 * back into `words` as interleaved (int16_t I, int16_t Q) pairs with DC removed,
 * avoiding any extra 64 KiB SRAM buffer!
 */
static void compute_folded_cp_interleaved(const int16_t *iq,
                                          size_t n,
                                          size_t lag,
                                          size_t win,
                                          uint32_t sym_num,
                                          uint32_t sym_den,
                                          size_t fold_bins,
                                          cp_fold_metrics_t *out)
{
    memset(out, 0, sizeof(*out));
    if (n <= lag + win + 16U || win > MAX_WIN || fold_bins > O2_FOLD_BINS) {
        return;
    }

    memset(s_fold_sum, 0, fold_bins * sizeof(float));
    memset(s_fold_cnt, 0, fold_bins * sizeof(uint16_t));
    memset(&s_ring, 0, sizeof(s_ring));

    int64_t sum_re = 0, sum_im = 0, sum_p1 = 0, sum_p2 = 0;
    size_t ring_idx = 0;
    uint32_t phase_num = 0;
    double total_rho = 0.0;
    size_t total_cnt = 0;

    for (size_t idx = lag; idx < n; ++idx) {
        int32_t i1 = iq[2U * idx];
        int32_t q1 = iq[2U * idx + 1U];
        int32_t i2 = iq[2U * (idx - lag)];
        int32_t q2 = iq[2U * (idx - lag) + 1U];

        int32_t re = i1 * i2 + q1 * q2;
        int32_t im = q1 * i2 - i1 * q2;
        int32_t p1 = i1 * i1 + q1 * q1;
        int32_t p2 = i2 * i2 + q2 * q2;

        sum_re += re - s_ring.re[ring_idx];
        sum_im += im - s_ring.im[ring_idx];
        sum_p1 += p1 - s_ring.p1[ring_idx];
        sum_p2 += p2 - s_ring.p2[ring_idx];

        s_ring.re[ring_idx] = re;
        s_ring.im[ring_idx] = im;
        s_ring.p1[ring_idx] = p1;
        s_ring.p2[ring_idx] = p2;

        ring_idx++;
        if (ring_idx == win) {
            ring_idx = 0;
        }

        if (idx >= lag + win) {
            int64_t avg_e = (sum_p1 + sum_p2) >> 1;
            float rho = 0.0f;
            if (avg_e > (int64_t)(win * 8U)) {
                float fre = (float)sum_re;
                float fim = (float)sum_im;
                float mag = sqrtf(fre * fre + fim * fim);
                rho = mag / (float)avg_e;
                if (rho > 1.0f) rho = 1.0f;
            }

            size_t bin = (size_t)(phase_num / sym_den);
            if (bin >= fold_bins) bin = fold_bins - 1U;
            s_fold_sum[bin] += rho;
            s_fold_cnt[bin]++;
            total_rho += (double)rho;
            total_cnt++;

            phase_num += sym_den;
            if (phase_num >= sym_num) phase_num -= sym_num;
        }
    }

    if (total_cnt == 0) {
        return;
    }

    out->mean_rho = (float)(total_rho / (double)total_cnt);

    float peak = 0.0f;
    for (size_t b = 0; b < fold_bins; ++b) {
        if (s_fold_cnt[b] > 0) {
            float avg = s_fold_sum[b] / (float)s_fold_cnt[b];
            s_fold_sum[b] = avg;
            if (avg > peak) peak = avg;
        } else {
            s_fold_sum[b] = -1.0f;
        }
    }

    float smooth_peak = 0.0f;
    for (size_t b = 0; b < fold_bins; ++b) {
        size_t b_next = (b + 1U < fold_bins) ? (b + 1U) : 0U;
        if (s_fold_sum[b] >= 0.0f && s_fold_sum[b_next] >= 0.0f) {
            float v = 0.5f * (s_fold_sum[b] + s_fold_sum[b_next]);
            if (v > smooth_peak) smooth_peak = v;
        }
    }

    float median = fast_median_01(s_fold_sum, fold_bins);
    if (median < 0.02f) median = 0.02f;

    out->peak_rho   = (smooth_peak > 0.0f) ? smooth_peak : peak;
    out->median_rho = median;
    out->pmr        = out->peak_rho / median;
}

static float compute_ctrl_mean_rho_interleaved(const int16_t *iq,
                                               size_t n,
                                               size_t lag,
                                               size_t win)
{
    if (n <= lag + win + 16U || win > MAX_WIN) {
        return 0.0f;
    }

    size_t step = (n - lag - win) / 32U;
    if (step < win) step = win;

    double rho_sum = 0.0;
    size_t count = 0;

    for (size_t start = lag; start + win <= n; start += step) {
        int64_t sum_re = 0, sum_im = 0, sum_p1 = 0, sum_p2 = 0;
        for (size_t k = 0; k < win; ++k) {
            size_t idx = start + k;
            int32_t i1 = iq[2U * idx];
            int32_t q1 = iq[2U * idx + 1U];
            int32_t i2 = iq[2U * (idx - lag)];
            int32_t q2 = iq[2U * (idx - lag) + 1U];
            sum_re += i1 * i2 + q1 * q2;
            sum_im += q1 * i2 - i1 * q2;
            sum_p1 += i1 * i1 + q1 * q1;
            sum_p2 += i2 * i2 + q2 * q2;
        }
        int64_t avg_e = (sum_p1 + sum_p2) >> 1;
        if (avg_e > (int64_t)(win * 8U)) {
            float mag = sqrtf((float)sum_re * (float)sum_re + (float)sum_im * (float)sum_im);
            float rho = mag / (float)avg_e;
            if (rho > 1.0f) rho = 1.0f;
            rho_sum += (double)rho;
            count++;
        }
    }
    return (count > 0) ? (float)(rho_sum / (double)count) : 0.0f;
}

bool ocusync_analyze_esp32_words(uint32_t *words, size_t n, ocusync_result_t *out)
{
    if (!words || !out || n < 2400U) {
        return false;
    }
    memset(out, 0, sizeof(*out));

    /* Hardware AGC gain code sits in bits [27:20] of each ESP32 dump word */
    uint8_t agc_gain = (uint8_t)((words[n / 2U] >> 20) & 0x7FU);
    out->agc_gain_code = agc_gain;

    /* Pass 1: unpack 10-bit signed I/Q in-place and compute DC mean */
    int16_t *iq = (int16_t *)words;
    int64_t sum_i = 0, sum_q = 0;
    for (size_t k = 0; k < n; ++k) {
        uint32_t w = words[k];
        int16_t i_val = (int16_t)((int32_t)(w << 22) >> 22);
        int16_t q_val = (int16_t)((int32_t)(w << 12) >> 22);
        iq[2U * k]      = i_val;
        iq[2U * k + 1U] = q_val;
        sum_i += i_val;
        sum_q += q_val;
    }

    int16_t dc_i = (int16_t)(sum_i / (int64_t)n);
    int16_t dc_q = (int16_t)(sum_q / (int64_t)n);

    /* Pass 2: subtract DC offset and measure AC power */
    double pwr_sum = 0.0;
    for (size_t k = 0; k < n; ++k) {
        int16_t di = (int16_t)(iq[2U * k] - dc_i);
        int16_t dq = (int16_t)(iq[2U * k + 1U] - dc_q);
        iq[2U * k]      = di;
        iq[2U * k + 1U] = dq;
        pwr_sum += (double)((int32_t)di * di + (int32_t)dq * dq);
    }

    double mean_pwr = pwr_sum / (double)n;
    out->dbfs = (mean_pwr > 1e-6) ? (float)(10.0 * log10(mean_pwr / 262144.0)) : -99.0f;
    out->est_rssi_dbm = estimate_rssi_dbm(out->dbfs, agc_gain);

    if (out->dbfs < MIN_SIGNAL_DBFS) {
        return false;
    }

    /* Control lag check (fast CW / BLE / LO-leakage veto) */
    out->ctrl_mean_rho = compute_ctrl_mean_rho_interleaved(iq, n, CTRL_LAG, CTRL_WIN);
    if (out->ctrl_mean_rho > MAX_CTRL_RHO) {
        return false;
    }

    /* OcuSync 2/3 (15 kHz) */
    cp_fold_metrics_t m_o2;
    compute_folded_cp_interleaved(iq, n, O2_LAG, O2_WIN, 3425U, 3U, O2_FOLD_BINS, &m_o2);
    out->o2_peak_rho   = m_o2.peak_rho;
    out->o2_median_rho = m_o2.median_rho;
    out->o2_pmr        = m_o2.pmr;

    /* OcuSync 4 (30 kHz) */
    cp_fold_metrics_t m_o4;
    compute_folded_cp_interleaved(iq, n, O4_LAG, O4_WIN, 3425U, 6U, O4_FOLD_BINS, &m_o4);
    out->o4_peak_rho   = m_o4.peak_rho;
    out->o4_median_rho = m_o4.median_rho;
    out->o4_pmr        = m_o4.pmr;

    /* Wi-Fi 802.11g/n veto */
    cp_fold_metrics_t m_wifi;
    compute_folded_cp_interleaved(iq, n, WIFI_LAG, WIFI_WIN, 64U, 1U, WIFI_FOLD_BINS, &m_wifi);
    out->wifi_peak_rho = m_wifi.peak_rho;

    return classify_results(out);
}
