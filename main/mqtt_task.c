/**
 * @file mqtt_task.c
 * @brief Task C — Wi-Fi management and MQTT telemetry (low priority, Core 0).
 *
 * Connection state machine
 * ------------------------
 * An EventGroup with two bits drives the connection logic:
 *
 *   WIFI_CONNECTED_BIT  — set by the Wi-Fi event handler on IP acquisition,
 *                         cleared on disconnection.
 *   MQTT_CONNECTED_BIT  — set by the MQTT event handler on CONNACK receipt,
 *                         cleared on disconnection or error.
 *
 * Task C waits for both bits before publishing.  If either is lost, it
 * simply waits until connectivity is restored.  Crucially, this design
 * never propagates reconnection delays to Tasks A or B — the sensor keeps
 * sampling and the FFT keeps running regardless of network state.
 *
 * Non-blocking telemetry
 * ----------------------
 * esp_mqtt_client_publish() with qos=0 uses an internal ring-buffer and
 * returns immediately.  qos=1 messages are re-queued automatically by the
 * MQTT client if the broker is temporarily unreachable.
 *
 * Payload format (JSON):
 *   {
 *     "ts"      : <unix-like µs timestamp>,
 *     "rms_g"   : 0.423,
 *     "peak_hz" : 25.0,
 *     "peak_g"  : 0.150,
 *     "fault"   : { "imbalance": false, "bearing": false }
 *   }
 */

#include "mqtt_task.h"
#include "fft_task.h"
#include "config.h"

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "mqtt_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

static const char *TAG = "mqtt_task";

/* Module-level handles shared between callbacks and mqtt_task() */
static esp_mqtt_client_handle_t s_mqtt_client = NULL;
static EventGroupHandle_t       s_net_events  = NULL;
static int                      s_wifi_retry  = 0;

// ---------------------------------------------------------------------------
// Wi-Fi event handler
// ---------------------------------------------------------------------------

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT) {
        switch (event_id) {
        case WIFI_EVENT_STA_START:
            esp_wifi_connect();
            break;

        case WIFI_EVENT_STA_DISCONNECTED:
            xEventGroupClearBits(s_net_events, WIFI_CONNECTED_BIT | MQTT_CONNECTED_BIT);
            if (s_wifi_retry < WIFI_MAX_RETRY) {
                s_wifi_retry++;
                ESP_LOGW(TAG, "Wi-Fi disconnected — retry %d/%d",
                         s_wifi_retry, WIFI_MAX_RETRY);
                esp_wifi_connect();
            } else {
                ESP_LOGE(TAG, "Wi-Fi: max retries reached");
            }
            break;

        default:
            break;
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Wi-Fi connected — IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        s_wifi_retry = 0;
        xEventGroupSetBits(s_net_events, WIFI_CONNECTED_BIT);
        /* Start MQTT client now that we have a network */
        esp_mqtt_client_start(s_mqtt_client);
    }
}

// ---------------------------------------------------------------------------
// MQTT event handler
// ---------------------------------------------------------------------------

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                                int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT broker connected");
        xEventGroupSetBits(s_net_events, MQTT_CONNECTED_BIT);
        break;

    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "MQTT broker disconnected");
        xEventGroupClearBits(s_net_events, MQTT_CONNECTED_BIT);
        break;

    case MQTT_EVENT_ERROR:
        ESP_LOGE(TAG, "MQTT error type: %d",
                 event->error_handle->error_type);
        break;

    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// Public — mqtt_init
// ---------------------------------------------------------------------------

esp_err_t mqtt_init(mqtt_task_params_t *params)
{
    s_net_events = params->network_events;

    /* NVS is required by the Wi-Fi driver for calibration data */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Initialise the TCP/IP stack and default Wi-Fi station interface */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    /* Register event handlers */
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));

    /* Configure SSID / password */
    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid     = WIFI_SSID,
            .password = WIFI_PASSWORD,
            /* Require WPA2 minimum for security */
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Configure MQTT client (broker started after Wi-Fi connects) */
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
    };
    s_mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        s_mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL));

    ESP_LOGI(TAG, "Wi-Fi + MQTT initialised — connecting to \"%s\"", WIFI_SSID);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Public — mqtt_task  (Task C)
// ---------------------------------------------------------------------------

void mqtt_task(void *pvParameters)
{
    mqtt_task_params_t    *params = (mqtt_task_params_t *)pvParameters;
    vibration_analysis_t   analysis;
    char                   json_buf[MQTT_JSON_BUF_SIZE];

    ESP_LOGI(TAG, "Task C started on Core %d, priority %d",
             xPortGetCoreID(), uxTaskPriorityGet(NULL));

    while (1) {
        /*
         * Wait for a new analysis result from Task B.
         * portMAX_DELAY keeps Task C blocked (off-CPU) when no data
         * is available, freeing Core 0 for the FFT computation.
         */
        if (xQueueReceive(params->input_queue, &analysis,
                          portMAX_DELAY) != pdTRUE) {
            continue;
        }

        /* Check connectivity before attempting to publish */
        EventBits_t bits = xEventGroupGetBits(params->network_events);
        bool connected = (bits & (WIFI_CONNECTED_BIT | MQTT_CONNECTED_BIT))
                      == (WIFI_CONNECTED_BIT | MQTT_CONNECTED_BIT);

        /* ---- Build JSON payload ---- */
        int len = snprintf(json_buf, sizeof(json_buf),
            "{"
            "\"ts\":%lld,"
            "\"rms_g\":%.4f,"
            "\"peak_hz\":%.2f,"
            "\"peak_g\":%.4f,"
            "\"fault\":{"
              "\"imbalance\":%s,"
              "\"bearing\":%s"
            "}"
            "}",
            analysis.timestamp_us,
            analysis.rms_g,
            analysis.peak_frequency_hz,
            analysis.peak_magnitude_g,
            analysis.imbalance_detected     ? "true" : "false",
            analysis.bearing_fault_detected ? "true" : "false");

        if (len < 0 || len >= (int)sizeof(json_buf)) {
            ESP_LOGE(TAG, "JSON buffer overflow");
            continue;
        }

        if (!connected) {
            ESP_LOGD(TAG, "Network unavailable — telemetry skipped");
            continue;
        }

        /* Publish vibration telemetry (QoS 0 — best effort, non-blocking) */
        esp_mqtt_client_publish(s_mqtt_client,
                                MQTT_TOPIC_VIBRATION,
                                json_buf, len,
                                MQTT_QOS_AT_MOST_ONCE, 0);

        /* Publish alarm on a separate topic for alerting systems (QoS 1) */
        if (analysis.imbalance_detected || analysis.bearing_fault_detected) {
            char alarm_buf[64];
            snprintf(alarm_buf, sizeof(alarm_buf),
                     "{\"imbalance\":%s,\"bearing\":%s}",
                     analysis.imbalance_detected     ? "true" : "false",
                     analysis.bearing_fault_detected ? "true" : "false");

            esp_mqtt_client_publish(s_mqtt_client,
                                    MQTT_TOPIC_ALARM,
                                    alarm_buf, (int)strlen(alarm_buf),
                                    MQTT_QOS_AT_LEAST_ONCE, 0);

            ESP_LOGW(TAG, "ALARM published to %s", MQTT_TOPIC_ALARM);
        }
    }
}
