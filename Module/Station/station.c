#include "station.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "station_dynamics.h"
#include "station_jointctrl.h"
#include "station_kinematics.h"

static bool Station_ValueFinite(float value)
{
    return (value - value) == 0.0f;
}

static bool Station_DirectionValid(int8_t direction)
{
    return direction == 1 || direction == -1;
}

static bool Station_ParamValid(const StationParam_t *param)
{
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        const StationJointLimit_t *limit = &param->limit[i];
        const StationJointGain_t *gain = &param->gain[i];

        if (!Station_ValueFinite(limit->min_deg) ||
            !Station_ValueFinite(limit->max_deg) ||
            limit->min_deg > limit->max_deg ||
            !Station_ValueFinite(gain->kp) ||
            !Station_ValueFinite(gain->ki) ||
            !Station_ValueFinite(gain->kd) ||
            !Station_ValueFinite(gain->d_alpha) ||
            gain->d_alpha < 0.0f || gain->d_alpha >= 1.0f ||
            !Station_ValueFinite(gain->sum_error_max) ||
            !Station_ValueFinite(gain->output_max) ||
            !Station_ValueFinite(gain->total_output_max) ||
            gain->output_max < 0.0f || gain->total_output_max < 0.0f)
        {
            return false;
        }
    }
    return true;
}

bool Station_Init(Station_t *station, const StationConfig_t *config)
{
    if (station == NULL || config == NULL || !(config->param.period_s > 0.0f) ||
        !Station_ParamValid(&config->param))
    {
        return false;
    }

    memset(station, 0, sizeof(*station));
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        if (config->periph.can[i] == NULL || config->periph.can[i]->can == NULL ||
            config->motor.joint[i] == NULL ||
            config->motor.motor_id[i] == 0U || config->motor.motor_id[i] > 32U ||
            !Station_DirectionValid(config->param.direction[i]))
        {
            return false;
        }
        for (uint8_t previous = 0U; previous < i; ++previous)
        {
            if (config->motor.motor_id[previous] == config->motor.motor_id[i])
            {
                return false;
            }
        }
    }

    station->config = *config;
    station->state = config->state.init_state;

    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        /* 电机由应用层 motor_init.c 创建，这里只绑定反馈 */
        if (Motor_BindCan(&config->motor.joint[i]->base, config->periph.can[i]) != pdPASS)
        {
            memset(station, 0, sizeof(*station));
            return false;
        }
        PIDInitialize(&station->joint_ctrl[i].pid,
                      config->param.gain[i].kp,
                      config->param.gain[i].ki,
                      config->param.gain[i].kd,
                      config->param.gain[i].d_alpha,
                      config->param.gain[i].sum_error_max,
                      config->param.gain[i].output_max);
        station->joint_ctrl[i].target_deg = 0.0f;
    }
    Station_ForwardKinematics(station);
    return true;
}

static void Station_AlignControlToFeedback(Station_t *station)
{
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        StationJointCtrl_t *ctrl = &station->joint_ctrl[i];

        PIDReset(&ctrl->pid);
        ctrl->target_deg = station->observer.joint_deg[i];
        ctrl->error_deg = 0.0f;
        ctrl->pd_torque_nm = 0.0f;
        ctrl->gravity_torque_nm = 0.0f;
        ctrl->output_torque_nm = 0.0f;
    }
}

bool Station_Enable(Station_t *station)
{
    return Station_SetState(station, STATION_PD);
}

bool Station_SetState(Station_t *station, StationState_t state)
{
    if (station == NULL)
    {
        return false;
    }
    if (state != STATION_PROTECTED && state != STATION_GRAVITY && state != STATION_PD)
    {
        return false;
    }
    if (state == station->state)
    {
        return true;
    }
    if (state == STATION_PROTECTED)
    {
        Station_Disable(station);
        return true;
    }

    Station_UpdateObservation(station);
    if (station->observer.feedback_valid_mask != STATION_ALL_JOINTS_MASK)
    {
        if (station->state != STATION_PROTECTED)
        {
            Station_Disable(station);
        }
        return false;
    }

    if (station->state == STATION_PROTECTED)
    {
        for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
        {
            if (station->config.motor.joint[i]->base.motorops.enable != NULL)
            {
                station->config.motor.joint[i]->base.motorops.enable(
                    &station->config.motor.joint[i]->base);
            }
        }
    }

    Station_AlignControlToFeedback(station);
    Station_SetGravityEnabled(station, true);
    station->state = state;
    return true;
}

bool Station_SetGravityEnabled(Station_t *station, bool enabled)
{
    if (station == NULL)
    {
        return false;
    }

    station->config.param.gravity.enable = enabled ? 1U : 0U;
    if (!enabled)
    {
        Station_GravityClear(station);
    }
    return true;
}

bool Station_GravityEnabled(const Station_t *station)
{
    return station != NULL &&
           station->config.param.gravity.enable != 0U &&
           STATION_GRAVITY_OUTPUT != 0;
}

void Station_Disable(Station_t *station)
{
    if (station == NULL)
    {
        return;
    }

    Station_SetGravityEnabled(station, false);
    Station_StopOutput(station);
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        Motor_t *motor = &station->config.motor.joint[i]->base;

        if (motor->motorops.disable != NULL)
        {
            motor->motorops.disable(motor);
        }
        PIDReset(&station->joint_ctrl[i].pid);
        station->joint_ctrl[i].pd_torque_nm = 0.0f;
        station->joint_ctrl[i].output_torque_nm = 0.0f;
    }
    Station_GravityClear(station);
    station->state = STATION_PROTECTED;
}

bool Station_SetTargetDeg(Station_t *station, uint8_t joint, float target_deg)
{
    if (station == NULL || joint >= STATION_JOINT_COUNT || !Station_ValueFinite(target_deg))
    {
        return false;
    }

    const StationJointLimit_t *limit = &station->config.param.limit[joint];

    station->joint_ctrl[joint].target_deg =
        target_deg > limit->max_deg ? limit->max_deg :
        (target_deg < limit->min_deg ? limit->min_deg : target_deg);
    return true;
}

bool Station_SetTargetsDeg(Station_t *station, const float target_deg[STATION_JOINT_COUNT])
{
    if (target_deg == NULL)
    {
        return false;
    }
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        if (!Station_SetTargetDeg(station, i, target_deg[i]))
        {
            return false;
        }
    }
    return true;
}

bool Station_CalibrateZero(Station_t *station)
{
    if (station == NULL)
    {
        return false;
    }

    Station_UpdateObservation(station);
    if (station->observer.feedback_valid_mask != STATION_ALL_JOINTS_MASK)
    {
        return false;
    }

    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        Motor_t *motor = &station->config.motor.joint[i]->base;

        motor->zero_point = motor->feedback.encoder;
        station->config.param.zero_point[i] = motor->zero_point;
        station->config.param.calibration_offset_deg[i] = 0.0f;
        station->observer.joint_deg[i] = 0.0f;
        station->observer.joint_omega_dps[i] = 0.0f;
        station->joint_ctrl[i].target_deg = 0.0f;
    }
    Station_ForwardKinematics(station);
    return true;
}

bool Station_SetDh(Station_t *station, const DH_Param_t dh[STATION_JOINT_COUNT])
{
    if (station == NULL || dh == NULL)
    {
        return false;
    }

    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        if (!Station_ValueFinite(dh[i].alpha_deg) || !Station_ValueFinite(dh[i].a_m) ||
            !Station_ValueFinite(dh[i].d_m) || !Station_ValueFinite(dh[i].theta_offset_deg))
        {
            return false;
        }
    }
    memcpy(station->config.param.dh, dh, sizeof(station->config.param.dh));
    station->config.param.kinematics_configured = 1U;
    Station_ForwardKinematics(station);
    return true;
}

bool Station_SetTcpTransform(Station_t *station, const float end_to_tcp[4][4])
{
    if (station == NULL || end_to_tcp == NULL)
    {
        return false;
    }

    for (uint8_t row = 0U; row < 4U; ++row)
    {
        for (uint8_t column = 0U; column < 4U; ++column)
        {
            if (!Station_ValueFinite(end_to_tcp[row][column]))
            {
                return false;
            }
        }
    }
    memcpy(station->config.param.end_to_tcp, end_to_tcp,
           sizeof(station->config.param.end_to_tcp));
    station->config.param.tcp_configured = 1U;
    Station_ForwardKinematics(station);
    return true;
}

void Station_Run(Station_t *station)
{
    if (station == NULL)
    {
        return;
    }

    Station_UpdateObservation(station);
    Station_ForwardKinematics(station);
    Station_GravityUpdate(station);

    if (station->state == STATION_PROTECTED)
    {
        /* 保护态持续发送零力矩，避免停留在上一次控制输出。 */
        Station_StopOutput(station);
        return;
    }
    if (station->observer.feedback_valid_mask != STATION_ALL_JOINTS_MASK)
    {
        Station_StopOutput(station);
        return;
    }
    Station_PositionControl(station);
}

bool Station_SetRelay(Station_t *station, bool enabled)
{
    if (station == NULL || station->config.periph.relay == NULL) {
        return false;
    }
    const GpioInstance_t *relay = station->config.periph.relay;
    const bool high = enabled == (relay->active_level == BSP_GPIO_LEVEL_HIGH);
    BSP_GPIO_Write(&relay->pin, high ? BSP_GPIO_LEVEL_HIGH : BSP_GPIO_LEVEL_LOW);
    return true;
}
