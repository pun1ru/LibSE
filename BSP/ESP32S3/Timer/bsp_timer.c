#include "bsp_timer.h"

#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_private/esp_clk.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

BSP_Timer_Time_t BSP_Timer_SysTime;
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t CYCCNT_RountCount;
static uint32_t CYCCNT_LAST;
uint64_t BSP_Timer_Cycle64;

/* 保护 CYCCNT_RountCount / CYCCNT_LAST，两个核心都可能调用 */
static portMUX_TYPE dwt_lock = portMUX_INITIALIZER_UNLOCKED;

static void BSP_Timer_CntUpdate(void);

void BSP_Timer_Init(uint32_t CPU_Freq_mHz)
{
    if (CPU_Freq_mHz == 0U) {
        CPU_FREQ_Hz = (uint32_t)esp_clk_cpu_freq();
    } else {
        CPU_FREQ_Hz = CPU_Freq_mHz * 1000000U;
    }
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000U;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000U;

    portENTER_CRITICAL(&dwt_lock);
    CYCCNT_RountCount = 0U;
    CYCCNT_LAST = esp_cpu_get_cycle_count();
    portEXIT_CRITICAL(&dwt_lock);
}

//计算两次调用经过的时间
float BSP_Timer_GetDeltaT(uint32_t *cnt_last)
{
    uint32_t cnt_now = esp_cpu_get_cycle_count();
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    BSP_Timer_CntUpdate();

    return dt;
}

//double类型
double BSP_Timer_GetDeltaT64(uint32_t *cnt_last)
{
    uint32_t cnt_now = esp_cpu_get_cycle_count();
    double dt = ((uint32_t)(cnt_now - *cnt_last)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    BSP_Timer_CntUpdate();

    return dt;
}

//更新系统时间
void BSP_Timer_SysTimeUpdate(void)
{
    uint64_t total;
    uint64_t sec, rem, rem_us_part;

    portENTER_CRITICAL(&dwt_lock);
    uint32_t cnt_now = esp_cpu_get_cycle_count();
    if (cnt_now < CYCCNT_LAST) {
        CYCCNT_RountCount++;
    }
    CYCCNT_LAST = cnt_now;
    total = ((uint64_t)CYCCNT_RountCount << 32) + (uint64_t)cnt_now;
    BSP_Timer_Cycle64 = total;
    portEXIT_CRITICAL(&dwt_lock);

    sec = total / CPU_FREQ_Hz;
    rem = total - sec * CPU_FREQ_Hz;
    BSP_Timer_SysTime.s = (uint32_t)sec;
    BSP_Timer_SysTime.ms = (uint16_t)(rem / CPU_FREQ_Hz_ms);
    rem_us_part = rem - (uint64_t)BSP_Timer_SysTime.ms * CPU_FREQ_Hz_ms;
    BSP_Timer_SysTime.us = (uint16_t)(rem_us_part / CPU_FREQ_Hz_us);
}

//返回从初始化开始经过的总时间
float BSP_Timer_GetTimeline_s(void)
{
    BSP_Timer_SysTimeUpdate();

    return BSP_Timer_SysTime.s + BSP_Timer_SysTime.ms * 0.001f + BSP_Timer_SysTime.us * 0.000001f;
}

float BSP_Timer_GetTimeline_ms(void)
{
    BSP_Timer_SysTimeUpdate();

    return BSP_Timer_SysTime.s * 1000 + BSP_Timer_SysTime.ms + BSP_Timer_SysTime.us * 0.001f;
}

uint64_t BSP_Timer_GetTimeline_us(void)
{
    BSP_Timer_SysTimeUpdate();

    return (uint64_t)BSP_Timer_SysTime.s * 1000000ULL + BSP_Timer_SysTime.ms * 1000ULL + BSP_Timer_SysTime.us;
}

static void BSP_Timer_CntUpdate(void)
{
    portENTER_CRITICAL(&dwt_lock);
    uint32_t cnt_now = esp_cpu_get_cycle_count();

    if (cnt_now < CYCCNT_LAST) {
        CYCCNT_RountCount++;
    }
    CYCCNT_LAST = cnt_now;
    portEXIT_CRITICAL(&dwt_lock);
}

//读取 CCOUNT 原始值，不改任何静态变量，多任务可同时调用
uint32_t BSP_Timer_GetCycle(void)
{
    return esp_cpu_get_cycle_count();
}

//CPU 周期数转微秒
float BSP_Timer_CycleToUs(uint32_t cycles)
{
    return (float)cycles / (float)CPU_FREQ_Hz_us;
}

//忙等
void BSP_Timer_Delay(float Delay)
{
    uint32_t tickstart = esp_cpu_get_cycle_count();
    uint32_t wait = (uint32_t)(Delay * (float)CPU_FREQ_Hz);

    while ((uint32_t)(esp_cpu_get_cycle_count() - tickstart) < wait) {
    }
}

uint32_t BSP_Timer_GetTickMs(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}
