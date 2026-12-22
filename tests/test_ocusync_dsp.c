#include "ocusync_dsp.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_failures = 0;

#define EXPECT_TRUE(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: expected true: %s\n", __FILE__, __LINE__, #cond); \
        g_failures++; \
    } \
} while (0)

#define EXPECT_EQ(a, b) do { \
    long long _a = (long long)(a), _b = (long long)(b); \
    if (_a != _b) { \
        fprintf(stderr, "FAIL %s:%d: %s (%lld) != %s (%lld)\n", \
                __FILE__, __LINE__, #a, _a, #b, _b); \
        g_failures++; \
    } \
} while (0)

/* Deterministic PRNG (xorshift32) + Box-Muller Gaussian noise */
static uint32_t s_rng = 0x12345678u;

static float rand_uniform(void)
{
    uint32_t x = s_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_rng = x;
    return (float)(x & 0x00FFFFFFu) / (float)0x01000000u;
}

static float rand_gauss(void)
{
    float u1 = rand_uniform();
    float u2 = rand_uniform();
    if (u1 < 1e-6f) u1 = 1e-6f;
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);
}

static int16_t clamp10(float v)
{
    int iv = (int)lroundf(v);
    if (iv > 511) iv = 511;
    if (iv < -512) iv = -512;
    return (int16_t)iv;
}

static uint32_t pack_esp32_word(int16_t i_val, int16_t q_val, uint8_t agc)
{
    uint32_t ui = ((uint32_t)(int32_t)i_val) & 0x3FFu;
    uint32_t uq = ((uint32_t)(int32_t)q_val) & 0x3FFu;
    return ui | (uq << 10) | ((uint32_t)(agc & 0x7Fu) << 20);
}

/**
 * Synthesize a realistic baseband OFDM waveform at fs = 16 MS/s with exact
 * subcarrier spacing `df_hz`, cyclic prefix `cp_us`, carrier offset `cfo_hz`,
 * random QPSK subcarriers, and AWGN noise at `snr_db` + DC offset.
 *
 * Uses broadband white-spectrum time-domain OFDM symbols (independent Gaussian
 * complex samples per useful symbol, with exact cyclic prefix copied from the
 * tail of the useful symbol — mathematically identical to IFFT of random QPSK
 * subcarriers across the full bandwidth, then low-pass filtered or CFO shifted!).
 */
static void synth_ofdm_esp32(uint32_t *words,
                             size_t n,
                             double tu_samples,
                             double cp_samples,
                             double cfo_hz,
                             float sig_rms,
                             float snr_db,
                             int16_t dc_i,
                             int16_t dc_q,
                             uint8_t agc)
{
    static float fi[OCUSYNC_MAX_SAMPLES];
    static float fq[OCUSYNC_MAX_SAMPLES];

    size_t tu_i = (size_t)llround(tu_samples);
    size_t cp_i = (size_t)llround(cp_samples);
    size_t sym_i = tu_i + cp_i;

    float noise_rms = sig_rms * powf(10.0f, -snr_db / 20.0f);
    double omega = 2.0 * M_PI * cfo_hz / (double)OCUSYNC_SAMPLE_RATE_HZ;

    /* Start at a random fractional symbol phase */
    size_t pos = 0;
    while (pos < n) {
        /* Generate one useful OFDM symbol of length tu_i (complex Gaussian = IFFT of QPSK) */
        static float sym_i_buf[2048];
        static float sym_q_buf[2048];
        for (size_t k = 0; k < tu_i; ++k) {
            sym_i_buf[k] = rand_gauss() * sig_rms * 0.7071f;
            sym_q_buf[k] = rand_gauss() * sig_rms * 0.7071f;
        }
        /* Emit CP (last cp_i samples of useful symbol) then useful symbol */
        for (size_t k = 0; k < sym_i && pos < n; ++k, ++pos) {
            size_t src = (k < cp_i) ? (tu_i - cp_i + k) : (k - cp_i);
            /* Apply carrier frequency offset (e.g. +/- 500 kHz half-MHz DJI center) */
            double ph = omega * (double)pos;
            float c = (float)cos(ph);
            float s = (float)sin(ph);
            float x_i = sym_i_buf[src] * c - sym_q_buf[src] * s;
            float x_q = sym_i_buf[src] * s + sym_q_buf[src] * c;
            fi[pos] = x_i + rand_gauss() * noise_rms * 0.7071f + (float)dc_i;
            fq[pos] = x_q + rand_gauss() * noise_rms * 0.7071f + (float)dc_q;
        }
    }

    for (size_t k = 0; k < n; ++k) {
        words[k] = pack_esp32_word(clamp10(fi[k]), clamp10(fq[k]), agc);
    }
}

static uint32_t g_buf[OCUSYNC_MAX_SAMPLES];

static void test_ocusync_o2_mini3_detection(void)
{
    /* DJI Mini 3 (OcuSync 2.0): 15 kHz spacing, +500 kHz offset, 6 dB SNR, DC offset */
    s_rng = 0x11223344u;
    synth_ofdm_esp32(g_buf, OCUSYNC_MAX_SAMPLES,
                     16000000.0 / 15000.0,  /* 1066.67 */
                     75.0,                   /* 4.69 us CP */
                     500000.0,               /* +500 kHz half-MHz DJI channel offset */
                     120.0f, 6.0f, 18, -12, 34);

    ocusync_result_t res;
    bool hit = ocusync_analyze_esp32_words(g_buf, OCUSYNC_MAX_SAMPLES, &res);
    printf("O2/O3 (6 dB SNR, +500 kHz): det=%s o2_peak=%.3f pmr=%.2f | o4_peak=%.3f pmr=%.2f | wifi=%.3f ctrl=%.3f rssi=%d\n",
           ocusync_mode_to_str(res.detected),
           res.o2_peak_rho, res.o2_pmr, res.o4_peak_rho, res.o4_pmr,
           res.wifi_peak_rho, res.ctrl_mean_rho, (int)res.est_rssi_dbm);
    EXPECT_TRUE(hit);
    EXPECT_EQ(res.detected, OCUSYNC_O2_O3);
}

static void test_ocusync_o4_flip_detection(void)
{
    /* DJI Flip (OcuSync 4.0): 30 kHz spacing, -500 kHz offset, 6 dB SNR */
    s_rng = 0x55667788u;
    synth_ofdm_esp32(g_buf, OCUSYNC_MAX_SAMPLES,
                     16000000.0 / 30000.0,  /* 533.33 */
                     37.5,                   /* 2.34 us CP */
                     -500000.0,              /* -500 kHz offset */
                     110.0f, 6.0f, -20, 15, 30);

    ocusync_result_t res;
    bool hit = ocusync_analyze_esp32_words(g_buf, OCUSYNC_MAX_SAMPLES, &res);
    printf("O4    (6 dB SNR, -500 kHz): det=%s o2_peak=%.3f pmr=%.2f | o4_peak=%.3f pmr=%.2f | wifi=%.3f ctrl=%.3f rssi=%d\n",
           ocusync_mode_to_str(res.detected),
           res.o2_peak_rho, res.o2_pmr, res.o4_peak_rho, res.o4_pmr,
           res.wifi_peak_rho, res.ctrl_mean_rho, (int)res.est_rssi_dbm);
    EXPECT_TRUE(hit);
    EXPECT_EQ(res.detected, OCUSYNC_O4);
}

static void test_wifi_80211gn_rejected(void)
{
    /* Wi-Fi 802.11g/n (312.5 kHz spacing, 0.8 us CP) at strong 15 dB SNR -> MUST REJECT */
    s_rng = 0xAABBCCDDu;
    synth_ofdm_esp32(g_buf, OCUSYNC_MAX_SAMPLES,
                     16000000.0 / 312500.0, /* 51.2 samples */
                     12.8,                   /* 0.8 us CP */
                     0.0, 140.0f, 15.0f, 5, 5, 25);

    ocusync_result_t res;
    bool hit = ocusync_analyze_esp32_words(g_buf, OCUSYNC_MAX_SAMPLES, &res);
    printf("Wi-Fi 11g/n (15 dB SNR):    det=%s o2_peak=%.3f pmr=%.2f | o4_peak=%.3f pmr=%.2f | wifi=%.3f ctrl=%.3f\n",
           ocusync_mode_to_str(res.detected),
           res.o2_peak_rho, res.o2_pmr, res.o4_peak_rho, res.o4_pmr,
           res.wifi_peak_rho, res.ctrl_mean_rho);
    EXPECT_TRUE(!hit);
    EXPECT_EQ(res.detected, OCUSYNC_NONE);
}

static void test_wifi_80211ax_rejected(void)
{
    /* Wi-Fi 6 / 802.11ax (78.125 kHz spacing, 1.6 us CP) -> MUST REJECT */
    s_rng = 0x99887766u;
    synth_ofdm_esp32(g_buf, OCUSYNC_MAX_SAMPLES,
                     16000000.0 / 78125.0,  /* 204.8 samples */
                     25.6,                   /* 1.6 us CP */
                     0.0, 140.0f, 15.0f, 0, 0, 28);

    ocusync_result_t res;
    bool hit = ocusync_analyze_esp32_words(g_buf, OCUSYNC_MAX_SAMPLES, &res);
    printf("Wi-Fi 11ax  (15 dB SNR):    det=%s o2_peak=%.3f pmr=%.2f | o4_peak=%.3f pmr=%.2f | wifi=%.3f ctrl=%.3f\n",
           ocusync_mode_to_str(res.detected),
           res.o2_peak_rho, res.o2_pmr, res.o4_peak_rho, res.o4_pmr,
           res.wifi_peak_rho, res.ctrl_mean_rho);
    EXPECT_TRUE(!hit);
    EXPECT_EQ(res.detected, OCUSYNC_NONE);
}

static void test_awgn_and_cw_rejected(void)
{
    /* 1. Broadband AWGN noise (e.g. microwave / busy 2.4 GHz floor) -> MUST REJECT */
    s_rng = 0xCAFEBABEu;
    for (size_t k = 0; k < OCUSYNC_MAX_SAMPLES; ++k) {
        int16_t iv = clamp10(rand_gauss() * 80.0f + 12.0f);
        int16_t qv = clamp10(rand_gauss() * 80.0f - 9.0f);
        g_buf[k] = pack_esp32_word(iv, qv, 55);
    }
    ocusync_result_t res;
    bool hit = ocusync_analyze_esp32_words(g_buf, OCUSYNC_MAX_SAMPLES, &res);
    printf("AWGN Noise:                 det=%s o2_peak=%.3f pmr=%.2f | o4_peak=%.3f pmr=%.2f | ctrl=%.3f\n",
           ocusync_mode_to_str(res.detected),
           res.o2_peak_rho, res.o2_pmr, res.o4_peak_rho, res.o4_pmr, res.ctrl_mean_rho);
    EXPECT_TRUE(!hit);

    /* 2. Strong narrowband CW / BLE tone -> MUST REJECT via control lag */
    for (size_t k = 0; k < OCUSYNC_MAX_SAMPLES; ++k) {
        double ph = 2.0 * M_PI * 1234567.0 * (double)k / (double)OCUSYNC_SAMPLE_RATE_HZ;
        int16_t iv = clamp10(150.0f * (float)cos(ph) + rand_gauss() * 10.0f);
        int16_t qv = clamp10(150.0f * (float)sin(ph) + rand_gauss() * 10.0f);
        g_buf[k] = pack_esp32_word(iv, qv, 22);
    }
    hit = ocusync_analyze_esp32_words(g_buf, OCUSYNC_MAX_SAMPLES, &res);
    printf("CW / BLE Tone:              det=%s ctrl=%.3f\n",
           ocusync_mode_to_str(res.detected), res.ctrl_mean_rho);
    EXPECT_TRUE(!hit);
}

int main(void)
{
    test_ocusync_o2_mini3_detection();
    test_ocusync_o4_flip_detection();
    test_wifi_80211gn_rejected();
    test_wifi_80211ax_rejected();
    test_awgn_and_cw_rejected();

    if (g_failures == 0) {
        printf("ALL OCUSYNC DSP UNIT TESTS PASSED\n");
        return 0;
    }
    fprintf(stderr, "OCUSYNC DSP UNIT TESTS FAILED: %d failure(s)\n", g_failures);
    return 1;
}
