#ifndef KRAB_WHEELCTRL_H
#define KRAB_WHEELCTRL_H
#include "krab.h"

/* 模块内部：先更新目标，再执行轮速闭环、功率限制和组发送。 */
void Krab_UpdateTarget(Krab_t *krab);
void Krab_WheelControl(Krab_t *krab);
#endif
