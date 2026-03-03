/**
 * @file mqtt_task.h
 * @brief Public interface for Task C — MQTT telemetry and alarm publishing.
 *
 * Task C runs at the lowest application priority on Core 0. It manages the
 * Wi-Fi and MQTT connections through an EventGroup and publishes JSON
 * payloads whenever a new vibration_analysis_t arrives from Task B.
 *
 * Network outages are handled gracefully: Task C keeps attempting
 * reconnection in the background while Tasks A and B continue operating
 * without any added latency.
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

// ---------------------------------------------------------------------------
// Data types
// ---------------------------------------------------------------------------

/**
 * @brief Parameters injected into Task C via pvParameters.
 */
typedef struct {
    QueueHandle_t      input_queue;     /**< Analysis results from Task B    */
    EventGroupHandle_t network_events;  /**< Shared Wi-Fi / MQTT state flags */
} mqtt_task_params_t;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/**
 * @brief Initialise NVS, TCP/IP stack, Wi-Fi, and the MQTT client.
 *
 * Must be called once from app_main() before mqtt_task() is created.
 *
 * @param params Pointer to the task parameter struct.
 * @return ESP_OK on success.
 */
esp_err_t mqtt_init(mqtt_task_params_t *params);

/**
 * @brief FreeRTOS task function for Task C.
 *
 * @param pvParameters Pointer to a mqtt_task_params_t struct.
 *                     Must remain valid for the lifetime of the task.
 */
void mqtt_task(void *pvParameters);
