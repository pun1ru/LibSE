#include "bsp_timer.h"

BSP_Timer_Time_t BSP_Timer_SysTime;
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t CYCCNT_RountCount;
static uint32_t CYCCNT_LAST;
uint64_t BSP_Timer_Cycle64;

static void BSP_Timer_CntUpdate(void);
//开启DWT计数器
void BSP_Timer_Init(uint32_t CPU_Freq_mHz)
{
    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000;
    CYCCNT_RountCount = 0;
}
//计算两次调用经过的时间
float BSP_Timer_GetDeltaT(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    BSP_Timer_CntUpdate();

    return dt;
}
//double类型
double BSP_Timer_GetDeltaT64(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    double dt = ((uint32_t)((cnt_now - *cnt_last)%4294967296)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    BSP_Timer_CntUpdate();

    return dt;
}
//更新系统时间
void BSP_Timer_SysTimeUpdate(void)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    static uint64_t CNT_TEMP1, CNT_TEMP2, CNT_TEMP3;

    BSP_Timer_CntUpdate();

    BSP_Timer_Cycle64 = (uint64_t)CYCCNT_RountCount * (uint64_t)UINT32_MAX + (uint64_t)cnt_now;
    CNT_TEMP1 = BSP_Timer_Cycle64 / CPU_FREQ_Hz;
    CNT_TEMP2 = BSP_Timer_Cycle64 - CNT_TEMP1 * CPU_FREQ_Hz;
    BSP_Timer_SysTime.s = CNT_TEMP1;
    BSP_Timer_SysTime.ms = CNT_TEMP2 / CPU_FREQ_Hz_ms;
    CNT_TEMP3 = CNT_TEMP2 - BSP_Timer_SysTime.ms * CPU_FREQ_Hz_ms;
    BSP_Timer_SysTime.us = CNT_TEMP3 / CPU_FREQ_Hz_us;
}
//返回从初始化开始经过的总时间
float BSP_Timer_GetTimeline_s(void)
{
    BSP_Timer_SysTimeUpdate();

    float BSP_Timer_Timelinef32 = BSP_Timer_SysTime.s + BSP_Timer_SysTime.ms * 0.001f + BSP_Timer_SysTime.us * 0.000001f;

    return BSP_Timer_Timelinef32;
}

float BSP_Timer_GetTimeline_ms(void)
{
    BSP_Timer_SysTimeUpdate();

    float BSP_Timer_Timelinef32 = BSP_Timer_SysTime.s * 1000 + BSP_Timer_SysTime.ms + BSP_Timer_SysTime.us * 0.001f;

    return BSP_Timer_Timelinef32;
}

uint64_t BSP_Timer_GetTimeline_us(void)
{
    BSP_Timer_SysTimeUpdate();

    uint64_t BSP_Timer_Timelinef32 = BSP_Timer_SysTime.s * 1000000 + BSP_Timer_SysTime.ms * 1000 + BSP_Timer_SysTime.us;

    return BSP_Timer_Timelinef32;
}

static void BSP_Timer_CntUpdate(void)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;

    if (cnt_now < CYCCNT_LAST)
        CYCCNT_RountCount++;

    CYCCNT_LAST = cnt_now;
}
//读取 CYCCNT 原始值，不改任何静态变量，多任务可同时调用
uint32_t BSP_Timer_GetCycle(void)
{
    return DWT->CYCCNT;
}
//CPU 周期数转微秒
float BSP_Timer_CycleToUs(uint32_t cycles)
{
    return (float)cycles / (float)CPU_FREQ_Hz_us;
}
//忙等
void BSP_Timer_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((DWT->CYCCNT - tickstart) < wait * (float)CPU_FREQ_Hz)
    {
    }
}

uint32_t BSP_Timer_GetTickMs(void)
{
    return HAL_GetTick();
}
