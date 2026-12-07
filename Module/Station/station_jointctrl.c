#include "station_jointctrl.h"

#include <math.h>

static float Station_Limit(float value, float limit)
{
    if (!(limit > 0.0f) || !((value - value) == 0.0f))
    {
        return 0.0f;
    }
    return value > limit ? limit : (value < -limit ? -limit : value);
}

static void Station_WriteMotorCommand(Motor_t *motor, float torque_nm)
{
    MotorCmd_t *command = &motor->motorcmd;

    switch (command->control_mode)
    {
    case MODE_MIT:
        command->position = 0.0f;
        command->velocity = 0.0f;
        command->kp = 0.0f;
        command->kd = 0.0f;
        command->torque = torque_nm;
        break;
    case MODE_TORQUE:
        command->torque = torque_nm;
        break;
    default:
        break;
    }
}

static void Station_SendCommands(Station_t *station)
{
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        Motor_t *motor = &station->config.motor.joint[i]->base;

        if (motor->motorops.sendcommand != NULL)
        {
            motor->motorops.sendcommand(motor);
        }
    }
}

void Station_PositionControl(Station_t *station)
{
    const bool pd_enabled = station->state == STATION_PD;

    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        StationJointCtrl_t *ctrl = &station->joint_ctrl[i];
        const StationJointGain_t *gain = &station->config.param.gain[i];
        float gravity_nm = 0.0f;

        ctrl->error_deg = ctrl->target_deg - station->observer.joint_deg[i];
        if (!pd_enabled)
        {
            PIDReset(&ctrl->pid);
            ctrl->pd_torque_nm = 0.0f;
            if (Station_GravityEnabled(station) &&
                station->gravity.output_active != 0U &&
                ((station->config.param.gravity.joint_mask >> i) & 1U) != 0U)
            {
                gravity_nm = station->gravity.torque_cmd[i];
            }
            ctrl->gravity_torque_nm = gravity_nm;
            ctrl->output_torque_nm =
                Station_Limit(gravity_nm, gain->total_output_max);
            Station_WriteMotorCommand(&station->config.motor.joint[i]->base,
                                      ctrl->output_torque_nm);
            continue;
        }

        ctrl->pd_torque_nm = PIDUpdate(&ctrl->pid, ctrl->error_deg);
        if (Station_GravityEnabled(station) &&
            station->gravity.output_active != 0U &&
            ((station->config.param.gravity.joint_mask >> i) & 1U) != 0U)
        {
            gravity_nm = station->gravity.torque_cmd[i];
        }
        ctrl->gravity_torque_nm = gravity_nm;
        ctrl->output_torque_nm =
            Station_Limit(ctrl->pd_torque_nm + gravity_nm, gain->total_output_max);
        Station_WriteMotorCommand(&station->config.motor.joint[i]->base,
                                  ctrl->output_torque_nm);
    }
    Station_SendCommands(station);
}

void Station_RequestFeedback(Station_t *station)
{
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        Motor_t *motor = &station->config.motor.joint[i]->base;

        if (motor->motorops.requestfeedback != NULL)
        {
            motor->motorops.requestfeedback(motor);
        }
    }
}

void Station_StopOutput(Station_t *station)
{
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        Station_WriteMotorCommand(&station->config.motor.joint[i]->base, 0.0f);
        station->joint_ctrl[i].pd_torque_nm = 0.0f;
        station->joint_ctrl[i].gravity_torque_nm = 0.0f;
        station->joint_ctrl[i].output_torque_nm = 0.0f;
    }
    Station_SendCommands(station);
}
