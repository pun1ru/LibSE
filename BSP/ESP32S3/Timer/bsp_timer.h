#ifndef _BSP_TIMER_H
#define _BSP_TIMER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ESP32-S3 是 Xtensa 内核，没有 Cortex-M 的 DWT。
 * 这里用 Xtensa 的 CCOUNT 周期计数器（32 位，随 CPU 频率计数）提供同一套接口。
 * CCOUNT 每个核心各有一个，两个核心之间有固定偏移，所以同一个 cnt_last
 * 要在同一个核心上使用，任务不要在两次读取之间切核。
 */
typedef struct
{
    uint32_t s;
    uint16_t ms;
    uint16_t us;
} BSP_Timer_Time_t;//保存系统运行时间

/* CPU_Freq_mHz 单位 MHz。传 0 表示使用当前 CPU 实际频率 */
void BSP_Timer_Init(uint32_t CPU_Freq_mHz);
float BSP_Timer_GetDeltaT(uint32_t *cnt_last);
double BSP_Timer_GetDeltaT64(uint32_t *cnt_last);
float BSP_Timer_GetTimeline_s(void);
float BSP_Timer_GetTimeline_ms(void);
uint64_t BSP_Timer_GetTimeline_us(void);
void BSP_Timer_Delay(float Delay);
void BSP_Timer_SysTimeUpdate(void);
uint32_t BSP_Timer_GetCycle(void);
/* 毫秒节拍，从系统启动算起，对应 STM32 的 HAL_GetTick() */
uint32_t BSP_Timer_GetTickMs(void);
float BSP_Timer_CycleToUs(uint32_t cycles);

extern BSP_Timer_Time_t BSP_Timer_SysTime;

#ifdef __cplusplus
}
#endif

#endif /* BSP_TIMER_H_ */
