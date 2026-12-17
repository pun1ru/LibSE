#ifndef REMOTE_INPUT_H
#define REMOTE_INPUT_H

#include "remote_types.h"
#include "remote_control.h"
#include "VT13_rc_ctrl.h"

#define VT13_FRAME_BYTES 21U

typedef struct {
    RemoteSource_t source;
    union {
        RC_Remote_t dt7;
        struct {
            uint8_t frame[VT13_FRAME_BYTES], used;
            VT13_RC_ctrl_t data;
            uint32_t sequence, errors, tick;
            bool online;
        } vt;
    } receiver;
} RemoteReceiver_t;

/* 在启动 UART 接收前选择协议。同一串口不混用两种解码器。 */
BaseType_t Remote_Bind(RemoteReceiver_t *remote, RemoteSource_t source, UartInstance_t *uart);
RemoteInput_t Remote_Read(const RemoteReceiver_t *remote);

#endif
