#include <esp_log.h>
#include <stdlib.h>
#include <string.h>

#include <esp_matter.h>

#include "relay.h"
#include "button.h"
#include "led.h"


#include <app/clusters/window-covering-server/window-covering-delegate.h>

void app_driver_set_delegate(uint16_t endpoint_id);

void app_driver_init(void);

esp_err_t app_driver_attribute_update(app_driver_handle_t driver_handle, uint16_t endpoint_id, uint32_t cluster_id,
                                      uint32_t attribute_id, esp_matter_attr_val_t *val);