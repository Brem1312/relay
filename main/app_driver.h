#include <esp_log.h>
#include <stdlib.h>
#include <string.h>

#include <esp_matter.h>

#include "relay.h"
#include "button.h"
#include "led.h"


#include <app/clusters/window-covering-server/window-covering-delegate.h>

#if CONFIG_VOLET_TRANSPORT_THREAD
#include "esp_openthread_types.h"

#define ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG()   \
    { .radio_mode = RADIO_MODE_NATIVE, }

#define ESP_OPENTHREAD_DEFAULT_HOST_CONFIG()    \
    { .host_connection_mode = HOST_CONNECTION_MODE_NONE, }

#define ESP_OPENTHREAD_DEFAULT_PORT_CONFIG()    \
    { .storage_partition_name = "nvs", .netif_queue_size = 10, .task_queue_size = 10, }
#endif


void app_driver_set_delegate(uint16_t endpoint_id);

void app_driver_report_initial_state(void);


void app_driver_init(void);

esp_err_t app_driver_attribute_update(app_driver_handle_t driver_handle, uint16_t endpoint_id, uint32_t cluster_id,
                                      uint32_t attribute_id, esp_matter_attr_val_t *val);


