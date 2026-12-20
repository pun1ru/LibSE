#ifndef LIBSE_CHASSIS_POWER_H
#define LIBSE_CHASSIS_POWER_H
#include <stdbool.h>
#include <stdint.h>

#include "chassis_motor_model.h"

#define CHASSIS_POWER_WHEELS 4U

typedef struct {
    float target_v, kp_w_per_v, min_w, max_w, max_valid_v;
    uint32_t timeout_ms;
} ChassisEnergyConfig_t;

typedef struct {
    float voltage_v;        // 电容组端电压，不是稳压输出
    uint32_t sample_ms;     // 收到新反馈时的 BSP_Timer_GetTickMs()，不可重复刷新旧数据
    bool valid;
} ChassisEnergyFeedback_t;

typedef struct {
    float error_low_rpm, error_high_rpm; // 四轮绝对转速误差之和
} ChassisAllocationConfig_t;

typedef struct {
    float budget_w, predicted_w, limited_w;
    float error_weight;     // 0 按需求功率，1 按转速误差
    float allocated_w[CHASSIS_POWER_WHEELS]; // 每轮分到的可控功率，不含固定损耗
    float scale[CHASSIS_POWER_WHEELS];
} ChassisPowerResult_t;

float ChassisEnergy_Budget(const ChassisEnergyConfig_t *cfg, const ChassisEnergyFeedback_t *feedback,
                           uint32_t now_ms, float base_w);

/* 输入为电机轴 RPM、C620 协议电流。所有数组均为四轮同序。 */
ChassisPowerResult_t ChassisPower_Limit(const ChassisPowerModel_t *model,
    const ChassisAllocationConfig_t *cfg, const float *rpm, const float *target_rpm,
    const float *current_raw, float budget_w);
#endif
