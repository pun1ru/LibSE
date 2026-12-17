#include "key.h"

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
