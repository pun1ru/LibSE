#ifndef _BSP_TIMER_H
#define _BSP_TIMER_H

#include "main.h"
#include "stdint.h"

typedef struct
{
    uint32_t s;
    uint16_t ms;
    uint16_t us;
} BSP_Timer_Time_t;//保存系统运行时间

void BSP_Timer_Init(uint32_t CPU_Freq_mHz);
float BSP_Timer_GetDeltaT(uint32_t *cnt_last);
double BSP_Timer_GetDeltaT64(uint32_t *cnt_last);
float BSP_Timer_GetTimeline_s(void);
float BSP_Timer_GetTimeline_ms(void);
uint64_t BSP_Timer_GetTimeline_us(void);
void BSP_Timer_Delay(float Delay);
void BSP_Timer_SysTimeUpdate(void);
uint32_t BSP_Timer_GetCycle(void);
/* 毫秒节拍，从系统启动算起 */
uint32_t BSP_Timer_GetTickMs(void);
float BSP_Timer_CycleToUs(uint32_t cycles);

extern BSP_Timer_Time_t BSP_Timer_SysTime;

#endif /* BSP_TIMER_H_ */
