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

using namespace esp_matter;
using namespace esp_matter::attribute;
using namespace esp_matter::endpoint;
using namespace chip::app::Clusters;

static const char *TAG = "main";
uint16_t wc_endpoint_id = 1;






    extern "C" void app_main()
    {      
    esp_err_t err = ESP_OK;
    nvs_flash_init();

    MEMORY_PROFILER_DUMP_HEAP_STAT("Bootup");

    app_driver_handle_t relay_handle = relay_init();
    led_init();
    button_driver_init();
    app_driver_init();
    
    node::config_t node_config;

    node_t *node = node::create(&node_config, app_attribute_update_cb, app_identification_cb);
    ESP_LOGI(TAG, "Matter node created");

    window_covering::config_t wc_config(static_cast<uint8_t>(chip::app::Clusters::WindowCovering::EndProductType::kRollerShade));
    wc_config.identify.identify_time =0;
    wc_config.window_covering.type =    static_cast<uint8_t>(chip::app::Clusters::WindowCovering::Type::kRollerShade);
    wc_config.window_covering.config_status = (1u << 0); 
    wc_config.window_covering.operational_status = 0x00;
    wc_config.window_covering.mode = 0x00;
    wc_config.window_covering.feature_flags = cluster::window_covering::feature::lift::get_id() | cluster::window_covering::feature::position_aware_lift::get_id();
    wc_config.window_covering.delegate = nullptr;


    endpoint_t *endpoint = window_covering::create(node, &wc_config, ENDPOINT_FLAG_NONE, relay_handle);


    wc_endpoint_id = endpoint::get_id(endpoint);
    ESP_LOGI(TAG, "window covering Endpoint created with endpoint_id %d", wc_endpoint_id);
    
    ESP_ERROR_CHECK(esp_matter::start(app_event_cb));
    app_driver_set_delegate(wc_endpoint_id);
    

    

    MEMORY_PROFILER_DUMP_HEAP_STAT("matter started");

    while (true) {
        MEMORY_PROFILER_DUMP_HEAP_STAT("Idle");
        vTaskDelay(10000 / portTICK_PERIOD_MS);
    }
    }   