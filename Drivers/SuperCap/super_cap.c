#include "super_cap.h"
#include "bsp_critical.h"
#include "bsp_timer.h"
#include <string.h>

static uint16_t SuperCap_ReadU16LE(const uint8_t *data)
{
    return (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
}

/* CAN_DispatchRx 已按标准帧 ID 匹配。中断只缓存最新帧，控制任务解析。 */
static void SuperCap_OnRx(void *context, uint16_t id, const uint8_t *data, uint8_t length)
{
    (void)id;
    SuperCap_t *cap = context;
    if (!data || length != sizeof(cap->rx.data)) return;
    UBaseType_t saved = BSP_CRITICAL_ENTER_FROM_ISR();
    memcpy(cap->rx.data, data, sizeof(cap->rx.data));
    cap->rx.sample_ms = BSP_Timer_GetTickMs();
    ++cap->rx.pending_count;
    BSP_CRITICAL_EXIT_FROM_ISR(saved);
}

bool SuperCap_BindCan(SuperCap_t *cap, CanInstance_t *can, uint16_t rx_id)
{
    if (!cap || !can || rx_id > CAN_STANDARD_ID_MAX) return false;
    *cap = (SuperCap_t){0};
    return CAN_BindRx(can, rx_id, SuperCap_OnRx, cap) == pdPASS;
}

void SuperCap_Update(SuperCap_t *cap, uint32_t timeout_ms, float max_valid_v)
{
    if (!cap) return;
    uint8_t data[8];
    BSP_CRITICAL_ENTER();
    const uint32_t count = cap->rx.pending_count;
    const uint32_t sample_ms = cap->rx.sample_ms;
    if (count) memcpy(data, cap->rx.data, sizeof(data));
    cap->rx.pending_count = 0;
    BSP_CRITICAL_EXIT();

    if (count) {
        cap->feedback.voltage_v = SuperCap_ReadU16LE(data) / 100.0f;
        cap->feedback.sample_ms = sample_ms;
        cap->feedback.valid = cap->feedback.voltage_v <= max_valid_v;
        cap->power_limit_w = SuperCap_ReadU16LE(data + 2);
        cap->output_power_w = SuperCap_ReadU16LE(data + 4);
        cap->input_power_abs_w = SuperCap_ReadU16LE(data + 6);
        cap->frame_counter += count;
    }
    cap->online = cap->feedback.valid && timeout_ms > 0 &&
                  BSP_Timer_GetTickMs() - cap->feedback.sample_ms <= timeout_ms;
    if (!cap->online) cap->feedback.valid = false;
}
