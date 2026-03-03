/**
 * @file config.h
 * @brief Compile-time configuration for the Industrial Vibration Monitor.
 *
 * Centralises every tunable parameter — hardware pins, FreeRTOS priorities,
 * FFT dimensions, and alarm thresholds — in a single header so board-specific
 * porting requires changes in only one place.
 */
#pragma once

#include "freertos/FreeRTOS.h"

// ===========================================================================
// FreeRTOS Task Configuration
// ===========================================================================

/**
 * Priority assignments follow a strict hierarchy:
 *   SENSOR > FFT > MQTT
 *
 * Task A (SENSOR) must never be preempted mid-sample, so it receives the
 * highest application priority. Tasks B and C run on Core 0 and may be
 * preempted by each other, but never by Wi-Fi or the TCP/IP stack, which
 * the ESP-IDF reserves lower numeric priorities for (despite higher conceptual
 * importance in the networking stack).
 */
#define SENSOR_TASK_PRIORITY    (configMAX_PRIORITIES - 1)  /**< Highest  */
#define FFT_TASK_PRIORITY       (configMAX_PRIORITIES - 2)  /**< Medium   */
#define MQTT_TASK_PRIORITY      (configMAX_PRIORITIES - 3)  /**< Lowest   */

#define SENSOR_TASK_STACK_SIZE  (4096U)   /**< bytes — I2C + small locals   */
#define FFT_TASK_STACK_SIZE     (8192U)   /**< bytes — static FFT buffer    */
#define MQTT_TASK_STACK_SIZE    (8192U)   /**< bytes — JSON + MQTT buffers  */

/**
 * @note Core pinning is the primary isolation mechanism.
 *       Pinning Task A to Core 1 keeps sensor sampling free from Wi-Fi ISRs,
 *       the lwIP stack, and MQTT callbacks, all of which run on Core 0.
 */
#define SENSOR_TASK_CORE        (1)       /**< Dedicated core for determinism */
#define FFT_TASK_CORE           (0)       /**< Shared processing core         */
#define MQTT_TASK_CORE          (0)       /**< Shared processing core         */

// ===========================================================================
// Sampling & Signal Processing
// ===========================================================================

#define SAMPLE_RATE_HZ          (100U)
#define SAMPLE_PERIOD_MS        (1000U / SAMPLE_RATE_HZ)  /**< 10 ms */

/**
 * FFT window of 512 samples at 100 Hz:
 *   - Acquisition time     : 5.12 s per window
 *   - Frequency resolution : 100 / 512 ≈ 0.195 Hz
 *   - Nyquist limit        : 50 Hz
 *
 * Must be a power of 2 for the radix-2 Cooley-Tukey algorithm.
 */
#define FFT_WINDOW_SIZE         (512U)

/** Raw sample queue (Task A → Task B): 2× window provides double-buffering. */
#define RAW_SAMPLE_QUEUE_LEN    (FFT_WINDOW_SIZE * 2U)

/**
 * Analysis result queue (Task B → Task C): length 1 enables
 * xQueueOverwrite() so Task C always reads the most recent result
 * without queue overflow, regardless of MQTT throughput.
 */
#define ANALYSIS_QUEUE_LEN      (1U)

// ===========================================================================
// I2C & MPU-6050 Hardware
// ===========================================================================

#define I2C_MASTER_SCL_IO       (22)
#define I2C_MASTER_SDA_IO       (21)
#define I2C_MASTER_FREQ_HZ      (400000)   /**< 400 kHz Fast-Mode */
#define I2C_MASTER_PORT         (I2C_NUM_0)

#define MPU6050_I2C_ADDR        (0x68)     /**< AD0 pin tied to GND */

/* MPU-6050 register map (relevant subset) */
#define MPU6050_REG_PWR_MGMT_1  (0x6B)
#define MPU6050_REG_SMPLRT_DIV  (0x19)
#define MPU6050_REG_CONFIG      (0x1A)
#define MPU6050_REG_ACCEL_CFG   (0x1C)
#define MPU6050_REG_ACCEL_XOUT  (0x3B)    /**< First of 6 accel data bytes */
#define MPU6050_REG_WHO_AM_I    (0x75)
#define MPU6050_WHO_AM_I_VAL    (0x68)

/**
 * ±8 g range (AFS_SEL = 2) → 4096 LSB/g.
 * Chosen to avoid saturation on common industrial motors (peak vibration
 * rarely exceeds 5 g) while retaining adequate resolution for fault detection.
 */
#define MPU6050_ACCEL_FS_8G     (0x10)    /**< Value for ACCEL_CONFIG reg */
#define ACCEL_SCALE_FACTOR      (4096.0f) /**< LSB per g                  */

/** DLPF bandwidth ≈ 44 Hz attenuates alias content above Nyquist (50 Hz). */
#define MPU6050_DLPF_BW_44HZ    (0x03)

/**
 * With DLPF active the internal sample rate is 1 kHz.
 * SMPLRT_DIV = (1000 / target_rate) - 1.  For 100 Hz: (1000/100)-1 = 9.
 */
#define MPU6050_SMPLRT_DIV      (9U)

// ===========================================================================
// Vibration Fault Detection — ISO 10816 / ISO 20816
// ===========================================================================

/**
 * Broadband RMS alarm threshold in g.
 * ISO 10816-3 Zone C/D boundary for motors ≤ 15 kW on rigid mounting
 * is ≈ 7.1 mm/s RMS, which corresponds to ~1.5 g at typical fault frequencies.
 * Adjust per machine class and mounting stiffness.
 */
#define ALARM_RMS_THRESHOLD_G   (1.5f)

/** Imbalance: 1× running speed for a 1500 RPM (50 Hz, 2-pole) motor = 25 Hz */
#define FAULT_IMBALANCE_HZ      (25.0f)

/**
 * Bearing outer-race defect frequency (BPFO) for a typical 6205 DGBB:
 *   BPFO ≈ 0.4 × N × RPM/60  (N = 9 rolling elements, 1500 RPM)
 *        ≈ 0.4 × 9 × 25 = 90 Hz  (approximated here as 87.5 Hz)
 */
#define FAULT_BEARING_BPFO_HZ   (87.5f)

/** ± frequency tolerance for bin matching (accounts for speed variation). */
#define FAULT_FREQ_TOLERANCE_HZ (3.0f)

// ===========================================================================
// Wi-Fi & MQTT
// ===========================================================================

#define WIFI_SSID               "YOUR_SSID"
#define WIFI_PASSWORD           "YOUR_PASSWORD"
#define WIFI_MAX_RETRY          (5)

#define MQTT_BROKER_URI         "mqtt://192.168.1.100"
#define MQTT_TOPIC_VIBRATION    "factory/motor1/vibration"
#define MQTT_TOPIC_ALARM        "factory/motor1/alarm"
#define MQTT_QOS_AT_MOST_ONCE   (0)
#define MQTT_QOS_AT_LEAST_ONCE  (1)

/** Maximum size of the JSON telemetry payload in bytes. */
#define MQTT_JSON_BUF_SIZE      (256U)

// ===========================================================================
// Event Group Bits (Wi-Fi / MQTT state machine)
// ===========================================================================

#define WIFI_CONNECTED_BIT      (BIT0)
#define MQTT_CONNECTED_BIT      (BIT1)
