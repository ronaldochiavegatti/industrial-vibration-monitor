/**
 * @file fft_task.h
 * @brief Public interface for Task B — FFT-based vibration analysis.
 *
 * Task B collects FFT_WINDOW_SIZE raw samples from the inter-task queue,
 * applies a Hanning window to reduce spectral leakage, runs a radix-2
 * Cooley-Tukey FFT, then checks the magnitude spectrum against known
 * fault frequencies to produce a vibration_analysis_t result.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// ---------------------------------------------------------------------------
// Data types
// ---------------------------------------------------------------------------

/**
 * @brief Vibration analysis result produced by Task B after each FFT window.
 *
 * Consumed by Task C (mqtt_task) for telemetry and alarm publishing.
 */
typedef struct {
    float   rms_g;                  /**< Broadband RMS acceleration in g        */
    float   peak_frequency_hz;      /**< Frequency of the highest spectral bin  */
    float   peak_magnitude_g;       /**< Magnitude at peak_frequency_hz in g    */
    bool    imbalance_detected;     /**< True if 1× RPM amplitude exceeds limit */
    bool    bearing_fault_detected; /**< True if BPFO amplitude exceeds limit   */
    int64_t timestamp_us;           /**< Timestamp of the last sample in window */
} vibration_analysis_t;

/**
 * @brief Parameters injected into Task B via pvParameters.
 */
typedef struct {
    QueueHandle_t input_queue;  /**< Raw samples from Task A (sensor_task)    */
    QueueHandle_t output_queue; /**< Analysis results to Task C (mqtt_task)   */
} fft_task_params_t;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/**
 * @brief FreeRTOS task function for Task B.
 *
 * @param pvParameters Pointer to a fft_task_params_t struct.
 *                     Must remain valid for the lifetime of the task.
 */
void fft_task(void *pvParameters);
