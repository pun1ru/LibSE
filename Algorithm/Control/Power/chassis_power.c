#include "chassis_power.h"
#include "algorism.h"
#include <math.h>

/* 电压外环：返回四轮合计可用的功率上限（W），不是下发给电容板的输入功率指令。 */
float ChassisEnergy_Budget(const ChassisEnergyConfig_t *cfg, const ChassisEnergyFeedback_t *feedback,
                           uint32_t now_ms, float base_w)
{
    if (!isfinite(base_w) || base_w <= 0) return 0;

    if (!cfg || !(cfg->max_w > 0) || !isfinite(cfg->max_w)) return base_w;

    // 电容反馈无效或超时，禁止额外放电补偿，预算不超过基础值和配置上限。
    const float fallback_w = fminf(base_w, cfg->max_w);
    
    if (!feedback || !feedback->valid || !cfg->timeout_ms ||
        now_ms - feedback->sample_ms > cfg->timeout_ms ||
        !(cfg->target_v > 0 && cfg->max_valid_v > cfg->target_v && cfg->kp_w_per_v > 0 &&
          cfg->min_w >= 0 && cfg->min_w <= cfg->max_w) ||
        !isfinite(cfg->max_valid_v + cfg->kp_w_per_v) ||
        !(feedback->voltage_v >= 0 && feedback->voltage_v <= cfg->max_valid_v)) return fallback_w;

    // 电压高于目标时允许增加预算，低于目标时降低预算，给充电留出余量。
    const float voltage_error_v = feedback->voltage_v - cfg->target_v;
    const float power_limit_w = base_w + cfg->kp_w_per_v * voltage_error_v;
    const float lower_limit_w = fminf(cfg->min_w, base_w);
    return DoubleEdgeLimiter(power_limit_w, lower_limit_w, cfg->max_w);
}

/* 大 P 分配：某轮分到的功率超出自身需求时，余量重新分给未满足的轮子。 */
static void AllocatePower(const float *demand_w, const float *error_rpm, float available_w,
                          ChassisPowerResult_t *result)
{
    // 每轮分配至少满足一个电机的需求，否则预算已分完；四个电机最多分配四轮。
    for (unsigned pass = 0; pass < CHASSIS_POWER_WHEELS && available_w > 0; ++pass) {
        float remaining_w = 0, total_error_rpm = 0;
        for (unsigned i = 0; i < CHASSIS_POWER_WHEELS; ++i) {
            if (demand_w[i] <= result->allocated_w[i]) continue;
            remaining_w += demand_w[i] - result->allocated_w[i];
            total_error_rpm += error_rpm[i];
        }
        if (remaining_w <= 0) break;
        // 剩余电机的误差全为零时，退回按剩余需求分配，避免除零。
        const float blend = total_error_rpm > 0 ? result->error_weight : 0;
        float used_w = 0;
        bool saturated = false;
        for (unsigned i = 0; i < CHASSIS_POWER_WHEELS; ++i) {
            const float need_w = demand_w[i] - result->allocated_w[i];
            if (need_w <= 0) continue;
            // 份额 = (1 - 权重) × 剩余需求占比 + 权重 × 绝对转速误差占比。
            float share = (1 - blend) * (need_w / remaining_w);
            if (blend > 0) share += blend * (error_rpm[i] / total_error_rpm);
            const float grant_w = available_w * share;
            if (grant_w >= need_w) {
                result->allocated_w[i] = demand_w[i];
                used_w += need_w;
                saturated = true;
            } else {
                result->allocated_w[i] += grant_w;
                used_w += grant_w;
            }
        }
        if (!saturated) break;
        available_w -= used_w;
    }
}

//功率模型 静态损耗+铜损(I2)+铁损(W2)+输出功率(IW)
/* current 是限功率前的 C620 电流协议值（非 A），rpm 是转子实测转速。
 * 模型系数已包含单位换算。调用方将各轮原电流乘以对应 scale，不改变方向。 */
ChassisPowerResult_t ChassisPower_Limit(const ChassisPowerModel_t *m,
    const ChassisAllocationConfig_t *cfg, const float *rpm, const float *target_rpm,
    const float *current, float budget_w)
{
    ChassisPowerResult_t result = {0};
    if (!m || !cfg || !rpm || !target_rpm || !current || !isfinite(budget_w) ||
        !(cfg->error_low_rpm >= 0 && cfg->error_high_rpm > cfg->error_low_rpm) ||
        !(m->torque_coeff >= 0 && m->speed_loss >= 0 && m->current_loss > 0 && m->idle_w >= 0))
        return result;//参数不对返回0

    float copper_loss_w[CHASSIS_POWER_WHEELS], drive_power_w[CHASSIS_POWER_WHEELS];
    float demand_w[CHASSIS_POWER_WHEELS], error_rpm[CHASSIS_POWER_WHEELS];
    float total_error_rpm = 0, speed_idle_loss_w = 0, total_demand_w = 0;
    for (unsigned i = 0; i < CHASSIS_POWER_WHEELS; ++i) {
        const ChassisMotorPower_t motor = ChassisMotor_Power(m, rpm[i], current[i]);
        copper_loss_w[i] = motor.copper_w;
        // 制动不抵扣其他轮的功率预算。
        drive_power_w[i] = fmaxf(0, motor.mechanical_w);
        // 本周期内视转速不变，转速损耗和静态损耗不随电流缩放，统一扣除。
        speed_idle_loss_w += motor.speed_idle_w;
        demand_w[i] = copper_loss_w[i] + drive_power_w[i];
        total_demand_w += demand_w[i];
        error_rpm[i] = fabsf(target_rpm[i] - rpm[i]);
        total_error_rpm += error_rpm[i];
    }
    if (!isfinite(speed_idle_loss_w + total_demand_w + total_error_rpm)) return result;
    result.budget_w = budget_w;
    result.predicted_w = speed_idle_loss_w + total_demand_w;
    result.limited_w = speed_idle_loss_w;
    // 固定损耗已用尽预算时，各轮倍率保持为零；预测损耗仍可能高于预算。
    if (budget_w <= speed_idle_loss_w) return result;
    const float available_w = budget_w - speed_idle_loss_w;
    if (available_w >= total_demand_w) {
        for (unsigned i = 0; i < CHASSIS_POWER_WHEELS; ++i) {
            result.allocated_w[i] = demand_w[i];
            result.scale[i] = 1;
        }
        result.limited_w = result.predicted_w;
        return result;
    }
    // 四轮绝对误差之和低于下阈值时按需求分，高于上阈值时按误差分，中间线性过渡。
    const float error_range_rpm = cfg->error_high_rpm - cfg->error_low_rpm;
    const float weight = (total_error_rpm - cfg->error_low_rpm) / error_range_rpm;
    result.error_weight = DoubleEdgeLimiter(weight, 0.0f, 1.0f);
    AllocatePower(demand_w, error_rpm, available_w, &result);
    //大于预算 计算电流二次方程=budgetw 解得scale为缩放倍率
    for (unsigned i = 0; i < CHASSIS_POWER_WHEELS; ++i) {
        /* 单轮可控功率：电流变为原来的 s 倍，铜损变为 s² 倍，机械功率变为 s 倍。
         * 解 copper_loss_w[i] * s² + drive_power_w[i] * s = grant_w，取 [0, 1] 内的根。 */
        const float grant_w = result.allocated_w[i];
        if (grant_w <= 0) continue;
        float scale = 1;
        if (grant_w < demand_w[i]) {
            /* 正根有理化，避免 drive_power_w 较大时相减丢失精度。 */
            const float discriminant = drive_power_w[i] * drive_power_w[i] + 4 * copper_loss_w[i] * grant_w;
            scale = 2 * grant_w / (drive_power_w[i] + sqrtf(discriminant));
            if (!isfinite(scale)) continue;
            scale = fminf(scale, 1);
        }
        result.scale[i] = scale;
        result.limited_w += (copper_loss_w[i] * scale + drive_power_w[i]) * scale;
    }
    return result;
}
