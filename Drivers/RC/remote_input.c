#include "remote_input.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static void VT13_Error(void *context)
{
    RemoteReceiver_t *r = context;
    r->receiver.vt.used = 0U;
    r->receiver.vt.online = false;
    ++r->receiver.vt.errors;
}

/* UART 中断中只拼帧和校验，归一化与手势处理留在任务中。 */
static void VT13_Receive(void *context, const uint8_t *bytes, uint16_t size)
{
    RemoteReceiver_t *r = context;
    uint8_t *frame = r->receiver.vt.frame;
    uint8_t *used = &r->receiver.vt.used;
    for (uint16_t i = 0; i < size; ++i) {
        frame[(*used)++] = bytes[i];
        if (*used != VT13_FRAME_BYTES) {
            continue;
        }
        VT13_RC_ctrl_t data;
        if (VT13_to_rc(frame, &data)) {
            r->receiver.vt.data = data;
            r->receiver.vt.tick = xTaskGetTickCountFromISR();
            r->receiver.vt.online = true;
            ++r->receiver.vt.sequence;
            *used = 0U;
        } else {
            memmove(frame, frame + 1, VT13_FRAME_BYTES - 1U);
            --*used;
        }
    }
}

BaseType_t Remote_Bind(RemoteReceiver_t *r, RemoteSource_t source, UartInstance_t *uart)
{
    *r = (RemoteReceiver_t){.source = source};
    if (source == REMOTE_DT7) {
        RC_Init(&r->receiver.dt7);
        return RC_Remote_BindUart(&r->receiver.dt7, uart);
    }
    if (source == REMOTE_VT13) {
        return UART_BindRx(uart, VT13_Receive, VT13_Error, r);
    }
    return pdFAIL;
}

static uint32_t Button(RemoteKey_t key, uint8_t level)
{
    return level == 1U ? (1UL << key) : 0U;
}

static void MapDT7(RemoteInput_t *out, const DT7RecData *d)
{
    out->rx = ((int)d->ch0 - 1024) / 660.0f;
    out->ry = ((int)d->ch1 - 1024) / 660.0f;
    out->lx = ((int)d->ch2 - 1024) / 660.0f;
    out->ly = ((int)d->ch3 - 1024) / 660.0f;
    out->wheel = ((int)d->ch4 - 1024) / 660.0f;
    out->switch_left = (RemoteSwitch_t)d->switch_left;
    out->switch_right = (RemoteSwitch_t)d->switch_right;
    out->mouse_x = d->Mouse.x;
    out->mouse_y = d->Mouse.y;
    out->mouse_z = d->Mouse.z;
    out->buttons = d->KeyBoard.key_code | Button(KEY_MOUSE_LEFT, d->Mouse.press_left)
                   | Button(KEY_MOUSE_RIGHT, d->Mouse.press_right);
}

static void MapVT13(RemoteInput_t *out, const VT13_RC_ctrl_t *d)
{
    switch (d->rc.mode_sw) {
    case 1U: out->mode_sw = SW_UP; break;
    case 2U: out->mode_sw = SW_DOWN; break;
    case 3U: out->mode_sw = SW_MID; break;
    default: out->mode_sw = SW_INVALID; break;
    }
    out->rx = d->rc.ch[0] / 660.0f;
    out->ry = d->rc.ch[1] / 660.0f;
    out->lx = d->rc.ch[2] / 660.0f;
    out->ly = d->rc.ch[3] / 660.0f;
    out->wheel = d->rc.wheel / 660.0f;
    out->mouse_x = d->mouse.x;
    out->mouse_y = d->mouse.y;
    out->mouse_z = d->mouse.z;
    out->buttons = d->key.v | Button(KEY_MOUSE_LEFT, d->mouse.press_l)
        | Button(KEY_MOUSE_RIGHT, d->mouse.press_r) | Button(KEY_MOUSE_MIDDLE, d->mouse.middle)
        | Button(KEY_RC_LEFT, d->rc.left_button) | Button(KEY_RC_RIGHT, d->rc.right_button)
        | Button(KEY_RC_TRIGGER, d->rc.shutter) | Button(KEY_RC_STOP, d->rc.stop);
}

RemoteInput_t Remote_Read(const RemoteReceiver_t *r)
{
    RemoteInput_t out = {0};
    DT7RecData dt;
    VT13_RC_ctrl_t vt;
    uint32_t tick = 0U;
    /* 与 UART 中断互斥，时间戳、帧序号和载荷来自同一帧。 */
    taskENTER_CRITICAL();
    if (r->source == REMOTE_DT7 && r->receiver.dt7.online) {
        dt = r->receiver.dt7.raw;
        tick = r->receiver.dt7.last_frame_tick;
        out.sequence = r->receiver.dt7.valid_frame_count;
        out.errors = r->receiver.dt7.error_count;
        out.source = REMOTE_DT7;
    } else if (r->source == REMOTE_VT13 && r->receiver.vt.online) {
        vt = r->receiver.vt.data;
        tick = r->receiver.vt.tick;
        out.sequence = r->receiver.vt.sequence;
        out.errors = r->receiver.vt.errors;
        out.source = REMOTE_VT13;
    }
    taskEXIT_CRITICAL();
    if ((uint32_t)xTaskGetTickCount() - tick > pdMS_TO_TICKS(RC_DBUS_ONLINE_TIMEOUT_MS)) {
        return (RemoteInput_t){0};
    }
    if (out.source == REMOTE_DT7) {
        MapDT7(&out, &dt);
    } else if (out.source == REMOTE_VT13) {
        MapVT13(&out, &vt);
    }
    return out;
}
