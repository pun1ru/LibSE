#include "imu_temp_ctrl.h"

#include <math.h>
#include <string.h>

static float IMUTemp_Output(IMUTempCtrl_t *ctrl, float pulse)
{
    const float max = ctrl->config.param.pid.output_max;
    if (!isfinite(pulse) || pulse < 0.0f) pulse = 0.0f;
    if (!isfinite(max) || max < 0.0f) pulse = 0.0f;
    else if (pulse > max) pulse = max;

    if (ctrl->config.periph.timer != NULL)
    {
        BSP_PWM_SetPulse(ctrl->config.periph.timer, ctrl->config.periph.channel,
                         (uint32_t)(pulse + 0.5f));
    }
    ctrl->output_pulse = pulse;
    return pulse;
}

void IMUTemp_Init(IMUTempCtrl_t *ctrl, const IMUTempConfig_t *config)
{
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->config = *config;
    const IMUTempPIDParam_t *p = &config->param.pid;
    PIDInitialize(&ctrl->pid, p->kp, p->ki, p->kd, p->d_alpha,
                  p->sum_error_max, p->output_max);

    if (config->periph.timer != NULL && config->param.enable)
    {
        BSP_PWM_SetPulse(config->periph.timer, config->periph.channel, 0U);
        BSP_PWM_Start(config->periph.timer, config->periph.channel);
    }
    ctrl->status = config->param.enable ? IMU_TEMP_SENSOR_INVALID : IMU_TEMP_DISABLED;
}

float IMUTemp_Update(IMUTempCtrl_t *ctrl, float temperature_c)
{
    const IMUTempParam_t *param = &ctrl->config.param;
    ctrl->temperature_c = temperature_c;
    ++ctrl->update_count;

    if (!param->enable || ctrl->config.periph.timer == NULL)
    {
        ctrl->status = IMU_TEMP_DISABLED;
        PIDReset(&ctrl->pid);
        return IMUTemp_Output(ctrl, 0.0f);
    }

    /* 传感器无效：非有限值或超出量程，关断并复位，不锁存，读数恢复后自动继续 */
    if (!isfinite(temperature_c) ||
        temperature_c < param->sensor_min_c ||
        temperature_c > param->sensor_max_c)
    {
        ctrl->status = IMU_TEMP_SENSOR_INVALID;
        PIDReset(&ctrl->pid);
        return IMUTemp_Output(ctrl, 0.0f);
    }

    /* 超温硬关断：达到上限立即关断并锁存，回落到上限减滞环以下才恢复 */
    if (temperature_c >= param->cutoff_temp_c ||
        (ctrl->status == IMU_TEMP_OVER_TEMP &&
         temperature_c > param->cutoff_temp_c - param->cutoff_hysteresis_c))
    {
        ctrl->status = IMU_TEMP_OVER_TEMP;
        PIDReset(&ctrl->pid);
        return IMUTemp_Output(ctrl, 0.0f);
    }

    ctrl->status = IMU_TEMP_RUNNING;
    float pulse = PIDUpdate(&ctrl->pid, param->target_temp_c - temperature_c);
    if (pulse < 0.0f) pulse = 0.0f;
    return IMUTemp_Output(ctrl, pulse);
}
