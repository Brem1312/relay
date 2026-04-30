/**
 * @file main.cpp
 * @brief Volet Roulant — ESP32-C6 entry point
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <esp_err.h>
#include <esp_log.h>
#include <nvs_flash.h>

#include <esp_matter.h>
#include <esp_matter_console.h>
#include <esp_matter_ota.h>

#include <log_heap_numbers.h>

#include "esp_matter_attribute_utils.h"

#include "app_logic.h"

#if CONFIG_VOLET_TRANSPORT_THREAD
#include <platform/ESP32/OpenthreadLauncher.h>
#endif

using namespace esp_matter;
using namespace esp_matter::attribute;
using namespace esp_matter::endpoint;
using namespace chip::app::Clusters;

/*
 * SW_VERSION_NUM must match the -vn argument used when creating the OTA image:
 *   python3 ota_image_tool.py create -vn 2 -vs "0.2" ...
 *
 * For Matter certification, software version must increment monotonically.
 * The string must match -vs exactly.
 *
 * These should ideally come from sdkconfig:
 *   CONFIG_DEVICE_SOFTWARE_VERSION=2
 *   CONFIG_DEVICE_SOFTWARE_VERSION_STRING="0.2"
 * But we define them here for clarity.
 */
#define SW_VERSION_NUM  2       /* integer, must match -vn in ota_image_tool */
#define SW_VERSION_STR  "0.2"  /* string,  must match -vs in ota_image_tool */

static const char *TAG = "main";
uint16_t wc_endpoint_id = 1;

extern "C" void app_main()
{
    esp_err_t err = ESP_OK;
    nvs_flash_init();

    ESP_LOGI(TAG, "This is Version %s (build %d)", SW_VERSION_STR, SW_VERSION_NUM);

    MEMORY_PROFILER_DUMP_HEAP_STAT("Bootup");

    app_driver_handle_t relay_handle = relay_init();
    led_init();
    button_driver_init();
    app_driver_init();

    node::config_t node_config;
    node_t *node = node::create(&node_config, app_attribute_update_cb, app_identification_cb);
    ESP_LOGI(TAG, "Matter node created");

    /*
     * OTA Requestor cluster MUST be added to endpoint 0 (root endpoint)
     * BEFORE esp_matter::start() — the descriptor is built at start time.
     *
     * Required for Matter certification: OTA Software Update Requestor
     * cluster (0x002A) on endpoint 0.
     */
    endpoint_t *root_endpoint = endpoint::get(node, 0);


    /*
     * Window covering endpoint
     */
    window_covering::config_t wc_config(
        static_cast<uint8_t>(chip::app::Clusters::WindowCovering::EndProductType::kRollerShade));
    wc_config.identify.identify_time = 0;
    wc_config.window_covering.type =
        static_cast<uint8_t>(chip::app::Clusters::WindowCovering::Type::kRollerShade);
    wc_config.window_covering.config_status      = (1u << 0);
    wc_config.window_covering.operational_status = 0x00;
    wc_config.window_covering.mode               = 0x00;
    wc_config.window_covering.feature_flags =
        cluster::window_covering::feature::lift::get_id() |
        cluster::window_covering::feature::position_aware_lift::get_id();
    wc_config.window_covering.delegate = nullptr;

    endpoint_t *endpoint = window_covering::create(node, &wc_config, ENDPOINT_FLAG_NONE, relay_handle);
    wc_endpoint_id = endpoint::get_id(endpoint);
    ESP_LOGI(TAG, "window covering Endpoint created with endpoint_id %d", wc_endpoint_id);

    /*
     * Init OTA requestor engine BEFORE start so it can hook into the
     * Matter stack during initialisation.
     */
    esp_err_t ota_err = esp_matter_ota_requestor_init();
    ESP_LOGI(TAG, "ota_requestor_init returned: %d (0=OK, %d=NOT_SUPPORTED)", 
         ota_err, ESP_ERR_NOT_SUPPORTED);



    #if CONFIG_VOLET_TRANSPORT_THREAD
        ESP_LOGI(TAG, "========================================");
        ESP_LOGI(TAG, "  Transport: THREAD");
        ESP_LOGI(TAG, "========================================");
        esp_openthread_platform_config_t config = {
            .radio_config = ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG(),
            .host_config  = ESP_OPENTHREAD_DEFAULT_HOST_CONFIG(),
            .port_config  = ESP_OPENTHREAD_DEFAULT_PORT_CONFIG(),
        };
        set_openthread_platform_config(&config);
    #else
        ESP_LOGI(TAG, "========================================");
        ESP_LOGI(TAG, "  Transport: WIFI");
        ESP_LOGI(TAG, "========================================");
    #endif


    ESP_ERROR_CHECK(esp_matter::start(app_event_cb));

    app_driver_set_delegate(wc_endpoint_id);



    MEMORY_PROFILER_DUMP_HEAP_STAT("matter started");

    while (true) {
        MEMORY_PROFILER_DUMP_HEAP_STAT("Idle");
        vTaskDelay(10000 / portTICK_PERIOD_MS);
    }
}