#include "bsp_compat.h"

/* 所有 BSP_CRITICAL_* 共用的自旋锁，见 BSP/bsp_critical.h */
portMUX_TYPE g_bsp_critical_lock = portMUX_INITIALIZER_UNLOCKED;
