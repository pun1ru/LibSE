#include "bsp_dwt.h"

#include "esp_cpu.h"
#include "esp_private/esp_clk.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

DWT_Time_t SysTime;
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t CYCCNT_RountCount;
static uint32_t CYCCNT_LAST;
uint64_t CYCCNT64;

/* 保护 CYCCNT_RountCount / CYCCNT_LAST，两个核心都可能调用 */
static portMUX_TYPE dwt_lock = portMUX_INITIALIZER_UNLOCKED;

static void DWT_CNT_Update(void);

void DWT_Init(uint32_t CPU_Freq_mHz)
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
float DWT_GetDeltaT(uint32_t *cnt_last)
{
    uint32_t cnt_now = esp_cpu_get_cycle_count();
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

//double类型
double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    uint32_t cnt_now = esp_cpu_get_cycle_count();
    double dt = ((uint32_t)(cnt_now - *cnt_last)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

//更新系统时间
void DWT_SysTimeUpdate(void)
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
    CYCCNT64 = total;
    portEXIT_CRITICAL(&dwt_lock);

    sec = total / CPU_FREQ_Hz;
    rem = total - sec * CPU_FREQ_Hz;
    SysTime.s = (uint32_t)sec;
    SysTime.ms = (uint16_t)(rem / CPU_FREQ_Hz_ms);
    rem_us_part = rem - (uint64_t)SysTime.ms * CPU_FREQ_Hz_ms;
    SysTime.us = (uint16_t)(rem_us_part / CPU_FREQ_Hz_us);
}

//返回从初始化开始经过的总时间
float DWT_GetTimeline_s(void)
{
    DWT_SysTimeUpdate();

    return SysTime.s + SysTime.ms * 0.001f + SysTime.us * 0.000001f;
}

float DWT_GetTimeline_ms(void)
{
    DWT_SysTimeUpdate();

    return SysTime.s * 1000 + SysTime.ms + SysTime.us * 0.001f;
}

uint64_t DWT_GetTimeline_us(void)
{
    DWT_SysTimeUpdate();

    return (uint64_t)SysTime.s * 1000000ULL + SysTime.ms * 1000ULL + SysTime.us;
}

static void DWT_CNT_Update(void)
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
uint32_t DWT_GetCycle(void)
{
    return esp_cpu_get_cycle_count();
}

//CPU 周期数转微秒
float DWT_CycleToUs(uint32_t cycles)
{
    return (float)cycles / (float)CPU_FREQ_Hz_us;
}

//忙等
void DWT_Delay(float Delay)
{
    uint32_t tickstart = esp_cpu_get_cycle_count();
    uint32_t wait = (uint32_t)(Delay * (float)CPU_FREQ_Hz);

    while ((uint32_t)(esp_cpu_get_cycle_count() - tickstart) < wait) {
    }
}
