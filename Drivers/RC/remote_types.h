#ifndef REMOTE_TYPES_H
#define REMOTE_TYPES_H

#include <stdint.h>

typedef enum { REMOTE_NONE, REMOTE_DT7, REMOTE_VT13 } RemoteSource_t;
typedef enum { SW_INVALID, SW_UP, SW_DOWN, SW_MID } RemoteSwitch_t;

/* 前 16 位对应两种协议的键盘原始位图，不依赖 C 位域布局。 */
typedef enum {
    KEY_W, KEY_S, KEY_A, KEY_D, KEY_SHIFT, KEY_CTRL, KEY_Q, KEY_E,
    KEY_R, KEY_F, KEY_G, KEY_Z, KEY_X, KEY_C, KEY_V, KEY_B,
    KEY_MOUSE_LEFT, KEY_MOUSE_RIGHT, KEY_MOUSE_MIDDLE,
    KEY_RC_LEFT, KEY_RC_RIGHT, KEY_RC_TRIGGER, KEY_RC_STOP,
    REMOTE_KEY_COUNT
} RemoteKey_t;

typedef struct {
    RemoteSource_t source; /* REMOTE_NONE 表示离线 */
    RemoteSwitch_t switch_left, switch_right, mode_sw;
    float lx, ly, rx, ry, wheel; /* [-1, 1] */
    int16_t mouse_x, mouse_y, mouse_z;
    uint32_t buttons;
    uint32_t sequence, errors;
} RemoteInput_t;

#endif
