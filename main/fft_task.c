/**
 * @file fft_task.c
 * @brief Task B — FFT-based vibration analysis (medium priority, Core 0).
 *
 * Algorithm overview
 * ------------------
 * 1. Block on the raw-sample queue until FFT_WINDOW_SIZE samples arrive
 *    from Task A.
 * 2. Apply a Hanning window to each sample before placing it into the
 *    complex buffer.  The window reduces spectral leakage that occurs when
 *    the signal is not perfectly periodic within the analysis window.
 * 3. Execute a radix-2 Cooley-Tukey in-place FFT (Decimation-In-Time).
 * 4. Compute the one-sided magnitude spectrum (bins 1 … N/2 − 1).
 * 5. Normalise, compute broadband RMS, locate the peak frequency, and
 *    compare spectral amplitudes at known fault frequencies against
 *    configured thresholds.
 * 6. Send the analysis result to the output queue using xQueueOverwrite()
 *    so that Task C always reads the latest result without overflow risk.
 *
 * Memory strategy
 * ---------------
 * The FFT complex buffer and the pre-computed Hanning coefficients are
 * declared as static locals inside fft_task().  This places them in the
 * task's stack frame at compile time (the stack is allocated from heap by
 * FreeRTOS at task creation).  Using static instead of automatic avoids
 * the overhead of initialising them on every window iteration.
 *
 * FFT_TASK_STACK_SIZE in config.h must be large enough to hold:
 *   complex_f_t[512] = 512 × 8 bytes = 4096 bytes
 *   float[512]       =                 2048 bytes
 *   plus task overhead ≈ 2 KB → 8192 bytes total is comfortable.
 */

#include "fft_task.h"
#include "sensor_task.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "fft_task";

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---------------------------------------------------------------------------
// Private type — complex float
// ---------------------------------------------------------------------------

typedef struct {
    float real;
    float imag;
} complex_f_t;

// ---------------------------------------------------------------------------
// Private — Radix-2 Cooley-Tukey FFT (Decimation-In-Time, in-place)
// ---------------------------------------------------------------------------

/**
 * @brief In-place radix-2 DIT FFT.
 *
 * Performs the bit-reversal permutation followed by log2(N) stages of
 * butterfly operations.  Twiddle factors are computed on-the-fly using
 * the recurrence w ← w × w_len to avoid a lookup table.
 *
 * Time complexity: O(N log N).
 *
 * @param x  Array of N complex samples, overwritten with FFT output.
 * @param N  Number of samples — MUST be a power of 2.
 */
static void fft_radix2(complex_f_t *x, uint16_t N)
{
    /* ---- Bit-reversal permutation ---- */
    for (uint16_t i = 1, j = 0; i < N; i++) {
        uint16_t bit = N >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            complex_f_t tmp = x[i];
            x[i] = x[j];
            x[j] = tmp;
        }
    }

    /* ---- Butterfly stages ---- */
    for (uint16_t len = 2; len <= N; len <<= 1) {
        /* Principal twiddle factor for this stage: e^{-j 2π / len} */
        float angle = -(float)(2.0 * M_PI) / (float)len;
        complex_f_t wlen = { cosf(angle), sinf(angle) };

        for (uint16_t i = 0; i < N; i += len) {
            complex_f_t w = { 1.0f, 0.0f };   /* w starts at e^0 = 1 */

            for (uint16_t k = 0; k < len / 2; k++) {
                complex_f_t u = x[i + k];
                complex_f_t t = {
                    x[i + k + len / 2].real * w.real
                        - x[i + k + len / 2].imag * w.imag,
                    x[i + k + len / 2].real * w.imag
                        + x[i + k + len / 2].imag * w.real
                };

                x[i + k]           = (complex_f_t){ u.real + t.real,
                                                     u.imag + t.imag };
                x[i + k + len / 2] = (complex_f_t){ u.real - t.real,
                                                     u.imag - t.imag };

                /* Twiddle recurrence: w ← w × wlen */
                float wr = w.real * wlen.real - w.imag * wlen.imag;
                w.imag   = w.real * wlen.imag + w.imag * wlen.real;
                w.real   = wr;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Private — Spectrum analysis
// ---------------------------------------------------------------------------

/**
 * @brief Analyse the FFT output and populate a vibration_analysis_t.
 *
 * Processes only the one-sided spectrum (bins 1 … N/2 − 1) to avoid
 * double-counting energy.  Bin 0 (DC) is excluded as it represents the
 * gravitational acceleration offset, not vibration.
 *
 * Normalisation factor 2/N compensates for the FFT length scaling and
 * converts the single-sided spectrum to physical amplitude in g.
 *
 * @param fft_out     FFT output buffer (N complex values, in-place result).
 * @param N           FFT size.
 * @param fs          Sample rate in Hz.
 * @param timestamp   Timestamp of the last sample in the window.
 */
static vibration_analysis_t analyse_spectrum(const complex_f_t *fft_out,
                                             uint16_t N, float fs,
                                             int64_t timestamp)
{
    vibration_analysis_t result = { 0 };
    result.timestamp_us = timestamp;

    const float freq_resolution = fs / (float)N;
    const float normalisation   = 2.0f / (float)N;

    float rms_sum = 0.0f;

    for (uint16_t k = 1; k < N / 2; k++) {
        float mag = sqrtf(fft_out[k].real * fft_out[k].real
                        + fft_out[k].imag * fft_out[k].imag)
                  * normalisation;

        /* Accumulate power for RMS */
        rms_sum += mag * mag;

        /* Track global spectral peak */
        if (mag > result.peak_magnitude_g) {
            result.peak_magnitude_g  = mag;
            result.peak_frequency_hz = k * freq_resolution;
        }

        /* ---- Fault frequency checks ---- */
        float bin_freq = k * freq_resolution;

        /* 1× RPM imbalance */
        if (fabsf(bin_freq - FAULT_IMBALANCE_HZ) < FAULT_FREQ_TOLERANCE_HZ) {
            if (mag > ALARM_RMS_THRESHOLD_G * 0.4f) {
                result.imbalance_detected = true;
            }
        }

        /* Outer-race bearing defect (BPFO) */
        if (fabsf(bin_freq - FAULT_BEARING_BPFO_HZ) < FAULT_FREQ_TOLERANCE_HZ) {
            if (mag > ALARM_RMS_THRESHOLD_G * 0.3f) {
                result.bearing_fault_detected = true;
            }
        }
    }

    result.rms_g = sqrtf(rms_sum);
    return result;
}

// ---------------------------------------------------------------------------
// Public — fft_task  (Task B)
// ---------------------------------------------------------------------------

void fft_task(void *pvParameters)
{
    fft_task_params_t *params = (fft_task_params_t *)pvParameters;

    /*
     * Static allocation keeps large buffers out of the automatic (call)
     * stack and avoids re-initialisation overhead on every window.
     */
    static complex_f_t s_fft_buf[FFT_WINDOW_SIZE];
    static float       s_hanning[FFT_WINDOW_SIZE];

    /* Pre-compute Hanning window coefficients once at startup */
    for (uint16_t i = 0; i < FFT_WINDOW_SIZE; i++) {
        s_hanning[i] = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i
                                            / (float)(FFT_WINDOW_SIZE - 1)));
    }

    uint16_t           sample_idx = 0;
    vibration_sample_t sample;
    int64_t            last_timestamp = 0;
    uint32_t           window_count   = 0;

    ESP_LOGI(TAG, "Task B started on Core %d, priority %d",
             xPortGetCoreID(), uxTaskPriorityGet(NULL));
    ESP_LOGI(TAG, "FFT: N=%u, fs=%u Hz, resolution=%.3f Hz",
             FFT_WINDOW_SIZE, SAMPLE_RATE_HZ,
             (float)SAMPLE_RATE_HZ / FFT_WINDOW_SIZE);

    while (1) {
        /*
         * Block indefinitely until a sample arrives from Task A.
         * This keeps Task B in the Blocked state and off the CPU
         * for the majority of time, leaving Core 0 free for Task C.
         */
        if (xQueueReceive(params->input_queue, &sample, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        last_timestamp = sample.timestamp_us;

        /*
         * Use Z-axis (perpendicular to the motor shaft) as it captures
         * radial vibration most effectively in typical vertical mounting.
         * Remove DC offset by working with acceleration directly; the
         * Hanning window further suppresses any residual DC leakage.
         */
        s_fft_buf[sample_idx].real = sample.accel_z_g * s_hanning[sample_idx];
        s_fft_buf[sample_idx].imag = 0.0f;
        sample_idx++;

        if (sample_idx < FFT_WINDOW_SIZE) {
            continue;   /* Window not yet full — collect more samples */
        }

        /* ---- Full window acquired: run FFT and analyse ---- */
        sample_idx = 0;
        window_count++;

        fft_radix2(s_fft_buf, FFT_WINDOW_SIZE);

        vibration_analysis_t result = analyse_spectrum(
            s_fft_buf, FFT_WINDOW_SIZE,
            (float)SAMPLE_RATE_HZ, last_timestamp);

        ESP_LOGI(TAG, "[W#%lu] RMS=%.3fg | Peak=%.1fHz (%.3fg) | "
                 "Imbalance=%s | Bearing=%s",
                 window_count,
                 result.rms_g,
                 result.peak_frequency_hz,
                 result.peak_magnitude_g,
                 result.imbalance_detected     ? "FAULT" : "OK",
                 result.bearing_fault_detected ? "FAULT" : "OK");

        if (result.rms_g > ALARM_RMS_THRESHOLD_G) {
            ESP_LOGW(TAG, "ISO 10816 ALARM — RMS %.3fg exceeds %.3fg threshold",
                     result.rms_g, ALARM_RMS_THRESHOLD_G);
        }

        /*
         * xQueueOverwrite() on a length-1 queue atomically replaces any
         * existing item, guaranteeing Task C always reads the latest
         * result and never causes Task B to block on a full queue.
         */
        xQueueOverwrite(params->output_queue, &result);
    }
}
