#ifndef LIBSE_KEY_H
#define LIBSE_KEY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t long_ms;
    uint32_t repeat_ms; /* 0 禁用连发 */
} KeyTiming_t;

typedef struct {
    uint32_t start_ms, repeat_start_ms;
    bool down, pressed, released, clicked, long_pressed, holding, repeat;
    bool inhibited;
} KeyState_t;

typedef enum { KEY_POS_NONE, KEY_POS_UP, KEY_POS_MID, KEY_POS_DOWN } KeyPosition_t;
typedef struct {
    KeyState_t up, mid, down;
    KeyPosition_t position, previous;
} SwitchState_t;

void KeySwitch_Update(SwitchState_t *sw, KeyPosition_t pos, bool reset,
                      uint32_t now_ms, const KeyTiming_t *timing);
KeyPosition_t KeySwitch_Analog(float value, KeyPosition_t last, float enter, float leave);

/* 首帧按住的键只提供电平，松开后才允许新事件。 */
void Key_Reset(KeyState_t *key, bool down);
/* 每次调用刷新一次脉冲；now_ms 使用单调毫秒计数，允许无符号回绕。 */
void Key_Update(KeyState_t *key, bool down, uint32_t now_ms, const KeyTiming_t *timing);

#endif
