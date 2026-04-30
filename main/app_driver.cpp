#include <esp_log.h>
#include <stdlib.h>
#include <string.h>

#include <esp_matter.h>
#include "app_driver.h"

/* Hardware includes moved here from app_driver.h (fix #10) */


#include <app/clusters/window-covering-server/window-covering-server.h>
#include <app/clusters/window-covering-server/window-covering-delegate.h>
#include <app-common/zap-generated/attributes/Accessors.h>
#include <platform/CHIPDeviceLayer.h>
#include <system/SystemLayer.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

using namespace chip::app::Clusters;
using namespace chip::app::Clusters::WindowCovering;
using namespace esp_matter;

static const char *TAG = "app_driver";
static uint16_t s_cb_endpoint_id = 0;
/* fix #9: removed extern wc_endpoint_id                        */
/* fix #1: removed s_timer_running (never set to true, unused)  */
/* fix #9: replaced s_pending_matter_target with a struct that  */
/*         also carries the endpoint_id                         */
typedef struct {
    uint16_t endpoint_id;
    uint16_t matter_target;
} pending_move_t;

static pending_move_t s_pending_move = { 0, UINT16_MAX };

/* fix #9: motor cmd now carries endpoint_id so motor_task      */
/*         can call report_position() without a global          */
typedef struct {
    bool     going_up;
    uint32_t run_ms;        /* 0 = run indefinitely until StopMotion */
    uint16_t endpoint_id;
} motor_timed_cmd_t;

static QueueHandle_t s_motor_queue = NULL;

/* fix #9: report_position() now takes endpoint_id explicitly   */
static inline void report_position(uint16_t endpoint_id)
{
    int pct = relay_get_position_pct();
    if (pct < 0) return;
    uint16_t matter_val = (uint16_t)(10000 - (pct * 100));
    
    chip::app::Clusters::WindowCovering::Attributes::
        CurrentPositionLiftPercent100ths::Set(endpoint_id, matter_val);
    
}

static void motor_state_work(intptr_t ctx)
{
    motor_state_t state = (motor_state_t)(ctx & 0xFFFF);
    uint16_t ep         = (uint16_t)((ctx >> 16) & 0xFFFF);

    uint8_t op = 0;
    if      (state == MOTOR_UP)   op = (1u << 0) | (1u << 2);
    else if (state == MOTOR_DOWN) op = (2u << 0) | (2u << 2);

    
    WindowCovering::Attributes::OperationalStatus::Set(ep, op);
    

    if (state == MOTOR_IDLE) {
        report_position(ep);

        int pct = relay_get_position_pct();
        if (pct >= 0) {
            uint16_t matter_val = (uint16_t)(10000 - (pct * 100));
            WindowCovering::Attributes::TargetPositionLiftPercent100ths::Set(ep, matter_val);
        }
    }
}

static void on_motor_state_change(motor_state_t new_state)
{
    intptr_t ctx = ((intptr_t)s_cb_endpoint_id << 16) | (intptr_t)new_state;
    (void)chip::DeviceLayer::PlatformMgr().ScheduleWork(motor_state_work, ctx);
}


/* ── Motor task ─────────────────────────────────────────────── */

static void motor_task(void *pvParam)
{
    motor_timed_cmd_t cmd;
    while (true) {
        if (xQueueReceive(s_motor_queue, &cmd, portMAX_DELAY) == pdTRUE) {
            relay_cut_opposite(cmd.going_up);
            vTaskDelay(pdMS_TO_TICKS(RELAY_INTERLOCK_MS));
            relay_apply_move(cmd.going_up);
            if (cmd.run_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(cmd.run_ms));
                relay_stop();
            }
        }
    }
}

void app_driver_init(void)
{
    s_motor_queue = xQueueCreate(1, sizeof(motor_timed_cmd_t));
    xTaskCreate(motor_task, "motor_task", 4096, NULL, 5, NULL);
}

static void move_timer_cb(chip::System::Layer *layer, void *ctx)
{
    /* fix #1: removed s_timer_running = false                   */
    /* fix #9: read from struct instead of bare global           */
    uint16_t endpoint_id   = s_pending_move.endpoint_id;
    uint16_t matter_target = s_pending_move.matter_target;

    int target_pct  = 100 - (matter_target / 100);
    int current_pct = relay_get_position_pct();

    if (current_pct < 0) {
        if (matter_target == 0 || matter_target == 10000) {
            motor_timed_cmd_t cmd = {
                .going_up    = (matter_target == 0),
                .run_ms      = 0,
                .endpoint_id = endpoint_id   /* fix #9 */
            };
            xQueueOverwrite(s_motor_queue, &cmd);
        } else {
            ESP_LOGW(TAG, "GoToLiftPercentage ignored — position unknown");
        }
        return;
    }

    if (target_pct == current_pct) return;

    bool going_up = target_pct > current_pct;
    int delta_pct = going_up ? (target_pct - current_pct) : (current_pct - target_pct);
    uint32_t run_ms = ((uint32_t)delta_pct * (uint32_t)relay_get_full_travel_ms()) / 100;

    motor_timed_cmd_t cmd = {
        .going_up    = going_up,
        .run_ms      = run_ms,
        .endpoint_id = endpoint_id   /* fix #9 */
    };
    xQueueOverwrite(s_motor_queue, &cmd);
}

/* ── Delegate ───────────────────────────────────────────────── */

class WindowCoveringDelegate : public Delegate
{
public:
    CHIP_ERROR HandleMovement(WindowCoveringType type) override
    {
        if (type != WindowCoveringType::Lift) return CHIP_NO_ERROR;

        chip::app::DataModel::Nullable<chip::Percent100ths> target;
        Attributes::TargetPositionLiftPercent100ths::Get(mEndpoint, target);
        if (target.IsNull()) return CHIP_NO_ERROR;

        /* fix #9: store both endpoint and target in the struct  */
        s_pending_move.endpoint_id   = mEndpoint;
        s_pending_move.matter_target = target.Value();

        chip::DeviceLayer::SystemLayer().StartTimer(
            chip::System::Clock::Milliseconds32(1100),
            move_timer_cb, nullptr);

        return CHIP_NO_ERROR;
    }

    CHIP_ERROR HandleStopMotion() override
    {
        xQueueReset(s_motor_queue);
        relay_stop();
        report_position(mEndpoint);  /* fix #9 */

        int pct = relay_get_position_pct();
        if (pct >= 0) {
        uint16_t matter_val = (uint16_t)(10000 - (pct * 100));
        WindowCovering::Attributes::TargetPositionLiftPercent100ths::Set(mEndpoint, matter_val);
    }
        return CHIP_NO_ERROR;
    }
};

static void report_initial_state_work(intptr_t ctx)
{
    uint16_t ep = (uint16_t)ctx;

    int pct = relay_get_position_pct();

    // If position unknown, default to 0 (fully closed — safe for a shutter)
    uint16_t matter_val = (pct >= 0) ? (uint16_t)(10000 - (pct * 100)) : 10000;

    WindowCovering::Attributes::CurrentPositionLiftPercent100ths::Set(ep, matter_val);
    WindowCovering::Attributes::TargetPositionLiftPercent100ths::Set(ep, matter_val);
    WindowCovering::Attributes::OperationalStatus::Set(ep, 0);

    ESP_LOGI(TAG, "Initial state pushed: %s (%d%%)",
             pct >= 0 ? "known" : "unknown — defaulting to closed",
             pct >= 0 ? pct : 0);
}


static WindowCoveringDelegate s_delegate;

void app_driver_set_delegate(uint16_t endpoint_id)
{
    s_cb_endpoint_id = endpoint_id;
    relay_set_motor_cb(on_motor_state_change);
    s_delegate.SetEndpoint(endpoint_id);
    WindowCovering::SetDefaultDelegate(endpoint_id, &s_delegate);


        // Push initial state so the app sees the device as live immediately
    (void)chip::DeviceLayer::PlatformMgr().ScheduleWork(
        report_initial_state_work, (intptr_t)endpoint_id);    
}

/* ── Attribute update ───────────────────────────────────────── */

esp_err_t app_driver_attribute_update(app_driver_handle_t driver_handle, uint16_t endpoint_id,
                                      uint32_t cluster_id, uint32_t attribute_id,
                                      esp_matter_attr_val_t *val)
{
    if (cluster_id != WindowCovering::Id) return ESP_OK;

    if (attribute_id == WindowCovering::Attributes::Mode::Id) {
        bool calibrating = (val->val.u8 & (1u << 1)) != 0;
        led_set_mode(calibrating ? LED_BREATHING : LED_OFF);
    }

    return ESP_OK;
}