#include "key.h"

/* 模拟量进入外档和退回中档使用不同阈值，避免临界抖动。 */
KeyPosition_t KeySwitch_Analog(float value, KeyPosition_t last, float enter, float leave)
{
    if (value >= enter || (last == KEY_POS_UP && value > leave)) return KEY_POS_UP;
    if (value <= -enter || (last == KEY_POS_DOWN && value < -leave)) return KEY_POS_DOWN;
    return KEY_POS_MID;
}

void KeySwitch_Update(SwitchState_t *sw, KeyPosition_t pos, bool reset,
                      uint32_t now_ms, const KeyTiming_t *timing)
{
    reset = reset || pos == KEY_POS_NONE || sw->position == KEY_POS_NONE;
    sw->previous = reset ? pos : sw->position;
    sw->position = pos;
    if (reset) {
        Key_Reset(&sw->up, pos == KEY_POS_UP);
        Key_Reset(&sw->mid, pos == KEY_POS_MID);
        Key_Reset(&sw->down, pos == KEY_POS_DOWN);
    } else {
        Key_Update(&sw->up, pos == KEY_POS_UP, now_ms, timing);
        Key_Update(&sw->mid, pos == KEY_POS_MID, now_ms, timing);
        Key_Update(&sw->down, pos == KEY_POS_DOWN, now_ms, timing);
    }
}

void Key_Reset(KeyState_t *key, bool down)
{
    *key = (KeyState_t){.down = down, .inhibited = down};
}

void Key_Update(KeyState_t *key, bool down, uint32_t now_ms, const KeyTiming_t *timing)
{
    if (key->inhibited) {
        Key_Reset(key, down);
        return;
    }
    key->pressed = down && !key->down;
    key->released = !down && key->down;
    key->down = down;
    key->clicked = key->long_pressed = key->repeat = false;
    if (key->pressed) {
        key->start_ms = now_ms;
    }
    if (!down && !key->released) {
        return;
    }
    /* 即使松开时恰好跨过长按阈值，也只报告一种手势。 */
    if (!key->holding && now_ms - key->start_ms >= timing->long_ms) {
        key->holding = key->long_pressed = true;
        key->repeat_start_ms = now_ms;
    }
    if (key->released) {
        key->clicked = !key->holding;
        key->holding = false;
    } else if (key->holding && timing->repeat_ms &&
               now_ms - key->repeat_start_ms >= timing->repeat_ms) {
        key->repeat = true;
        key->repeat_start_ms = now_ms;
    }
}
