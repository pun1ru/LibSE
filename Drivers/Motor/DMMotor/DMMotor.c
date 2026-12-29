#include "DMMotor.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

//uint16_t与float之间的映射函数
static uint16_t DMMotor_Encode(float value, float min, float max, uint8_t bits)
{
    if (value < min)
    {
        value = min;
    }
    else if (value > max)
    {
        value = max;
    }
    return (uint16_t)((value - min) * (float)((1U << bits) - 1U) / (max - min));
}

static float DMMotor_Decode(uint16_t value, float min, float max, uint8_t bits)
{
    return (float)value * (max - min) / (float)((1U << bits) - 1U) + min;
}

/* 逆向恢复软件零点，多圈目标保留圈数，仅单圈目标折回协议区间。 */
static bool DMMotor_MitPosition(const Motor_t *base, float target, float *position)
{
    const DMMotor_t *motor = (const DMMotor_t *)base;
    const LSB *lsb = &motor->motor_config.lsb;
    if (!base->feedback_angle_valid || !isfinite(target))
        return false;
    const float zero = DMMotor_Decode(base->zero_point, lsb->p_min, lsb->p_max, 16U);
    if (motor->motor_config.direct_multi_turn)
    {
        const float native = zero + target;
        if (motor->motor_config.control_mode != MODE_MIT || !isfinite(native) ||
            native < lsb->p_min || native > lsb->p_max)
            return false;
        *position = native;
        return true;
    }
    if (fabsf(lsb->p_min + MOTOR_PI) > 0.001f || fabsf(lsb->p_max - MOTOR_PI) > 0.001f)
        return false;
    *position = remainderf(zero + target, MOTOR_TWO_PI);
    return isfinite(*position);
}

static void DMMotor_SendFrame(DMMotor_t *motor, uint16_t id, const uint8_t data[8])
{
    (void)CANTransmit_Enqueue(motor->base.can, id, data);
}

/* 使能、失能、清错等特殊帧也属于当前模式的控制帧，必须使用与控制帧相同的 ID。
 * 位置速度模式为 CAN_ID + 0x100，速度模式为 CAN_ID + 0x200，MIT 扭矩模式使用基础 ID。 */
static uint16_t DMMotor_ControlId(const DMMotor_t *motor)
{
    switch (motor->base.motorcmd.control_mode) {
    case MODE_POSITION:
        return (uint16_t)(motor->motor_config.motor_id + 0x100U);
    case MODE_VELOCITY:
        return (uint16_t)(motor->motor_config.motor_id + 0x200U);
    default:
        return motor->motor_config.motor_id;
    }
}

static void DMMotor_SendEnable(Motor_t *base)
{
    DMMotor_t *motor = (DMMotor_t *)base;
    uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU,
                       0xFFU, 0xFFU, 0xFFU, 0xFCU};
    DMMotor_SendFrame(motor, DMMotor_ControlId(motor), data);
}

static void DMMotor_SendDisable(Motor_t *base)
{
    DMMotor_t *motor = (DMMotor_t *)base;
    uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU,
                       0xFFU, 0xFFU, 0xFFU, 0xFDU};
    DMMotor_SendFrame(motor, DMMotor_ControlId(motor), data);
}

static void DMMotor_SendClearError(Motor_t *base)
{
    DMMotor_t *motor = (DMMotor_t *)base;
    uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU,
                       0xFFU, 0xFFU, 0xFFU, 0xFBU};
    DMMotor_SendFrame(motor, DMMotor_ControlId(motor), data);
}

static void DMMotor_SendFromBase(Motor_t *base)
{
    DMMotor_SendCommand((DMMotor_t *)base);
}

static void DMMotor_FeedbackFromBase(Motor_t *base, const uint8_t *data,
                                     uint32_t rec_id)
{
    DMMotor_Feedback((DMMotor_t *)base, data, rec_id);
}

void DMMotor_Feedback(DMMotor_t *motor, const uint8_t data[8],uint32_t rec_id)
{
    if(rec_id != motor->motor_config.feedback_id ||
       (data[0] & 0x0FU) != (motor->motor_config.motor_id & 0x0FU))
    {
        return;
    }
    Feedback_t *feedback = &motor->base.feedback;
    feedback->timestamp++;
    const LSB *limits = &motor->motor_config.lsb;
    uint16_t position_raw = ((uint16_t)data[1] << 8) | data[2];
    uint16_t velocity_raw = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    uint16_t torque_raw = ((uint16_t)(data[4] & 0x0FU) << 8) | data[5];
    feedback->encoder = position_raw;
    /* POS 按 [P_MIN, P_MAX] 线性映射为 rad，zero_point 是同一映射下的原始值 */
    const float native_rad = DMMotor_Decode(position_raw, limits->p_min, limits->p_max, 16U);
    const float position_rad = native_rad - DMMotor_Decode(motor->base.zero_point, limits->p_min,
                                                          limits->p_max, 16U);
    if (motor->motor_config.direct_multi_turn)
    {
        feedback->multi_angle_rad = motor->motor_config.control_mode == MODE_MIT ? position_rad : native_rad;
        feedback->abs_angle_rad = remainderf(feedback->multi_angle_rad, MOTOR_TWO_PI);
        feedback->abs_angle_deg = feedback->abs_angle_rad * MOTOR_RAD_TO_DEG;
        feedback->multi_angle_deg = feedback->multi_angle_rad * MOTOR_RAD_TO_DEG;
        motor->base.feedback_angle_valid = 1U;
    }
    else
    {
        Motor_UpdateFeedbackAngle(&motor->base, position_rad);
    }
    feedback->omega_rads = DMMotor_Decode(velocity_raw, limits->v_min,
                                          limits->v_max, 12U);
    feedback->velocity_rpm = feedback->omega_rads * MOTOR_RADS_TO_RPM;
    feedback->torque_nm = DMMotor_Decode(torque_raw, limits->t_min,
                                         limits->t_max, 12U);
    feedback->temp = (float)data[7];   /* T_Rotor 线圈温度 */
    uint8_t status_code = data[0] >> 4;
    feedback->error_id = status_code > 1U ? status_code : 0U;
    switch (feedback->error_id) {
    case 0x0:
        feedback->status = status_code == 1U ? MOTOR_ENABLED : MOTOR_DISABLED;
        break;
    case 0x8:
        feedback->status = MOTOR_OVERVOLTAGE;
        break;
    case 0x9:
        feedback->status = MOTOR_UNDERVOLTAGE;
        break;
    case 0xA:
        feedback->status = MOTOR_OVERCURRENT;
        break;
    case 0xB:
        feedback->status = MOTOR_MOS_OVERTEMP;
        break;
    case 0xC:
        feedback->status = MOTOR_COIL_OVERTEMP;
        break;
    case 0xD:
        feedback->status = MOTOR_COMM_LOST;
        break;
    case 0xE:
        feedback->status = MOTOR_OVERLOAD;
        break;
    default:
        feedback->status = MOTOR_FAULT;
        break;
    }
}

void DMMotor_Init(DMMotor_t *motor, BSP_CAN_Handle_t *can,
                  const DMMotorConfig_t *config)
{
    DMMotorConfig_t saved_config = *config;
    switch (saved_config.motor_type) {
    case DM_4310:
        if (saved_config.lsb.p_max > saved_config.lsb.p_min) {
            break;  /* 调用方已给出 LSB（与电机上位机里的 PMAX/VMAX/TMAX 一致），不覆盖 */
        }
#if DM4310_USE_LEGACY_LSB
        saved_config.lsb.p_min = DM4310_LEGACY_P_MIN;
        saved_config.lsb.p_max = DM4310_LEGACY_P_MAX;
        saved_config.lsb.v_min = DM4310_LEGACY_V_MIN;
        saved_config.lsb.v_max = DM4310_LEGACY_V_MAX;
        saved_config.lsb.kp_min = DM4310_LEGACY_KP_MIN;
        saved_config.lsb.kp_max = DM4310_LEGACY_KP_MAX;
        saved_config.lsb.kd_min = DM4310_LEGACY_KD_MIN;
        saved_config.lsb.kd_max = DM4310_LEGACY_KD_MAX;
        saved_config.lsb.t_min = DM4310_LEGACY_T_MIN;
        saved_config.lsb.t_max = DM4310_LEGACY_T_MAX;
#else
        saved_config.lsb.p_min = DM4310_P_MIN;
        saved_config.lsb.p_max = DM4310_P_MAX;
        saved_config.lsb.v_min = DM4310_V_MIN;
        saved_config.lsb.v_max = DM4310_V_MAX;
        saved_config.lsb.kp_min = DM4310_KP_MIN;
        saved_config.lsb.kp_max = DM4310_KP_MAX;
        saved_config.lsb.kd_min = DM4310_KD_MIN;
        saved_config.lsb.kd_max = DM4310_KD_MAX;
        saved_config.lsb.t_min = DM4310_T_MIN;
        saved_config.lsb.t_max = DM4310_T_MAX;
#endif
        break;
    case DM_4340:
        if (saved_config.lsb.p_max > saved_config.lsb.p_min) {
            break;  /* 调用方已给出 LSB（与电机上位机里的 PMAX/VMAX/TMAX 一致），不覆盖 */
        }
        /* 没给 LSB 时沿用老工程 DM_driver.h 的 P±12.5 V±30 T±10，老工程 4340 与 4310 共用这一套 */
        saved_config.lsb.p_min = DM4310_LEGACY_P_MIN;
        saved_config.lsb.p_max = DM4310_LEGACY_P_MAX;
        saved_config.lsb.v_min = DM4310_LEGACY_V_MIN;
        saved_config.lsb.v_max = DM4310_LEGACY_V_MAX;
        saved_config.lsb.kp_min = DM4310_LEGACY_KP_MIN;
        saved_config.lsb.kp_max = DM4310_LEGACY_KP_MAX;
        saved_config.lsb.kd_min = DM4310_LEGACY_KD_MIN;
        saved_config.lsb.kd_max = DM4310_LEGACY_KD_MAX;
        saved_config.lsb.t_min = DM4310_LEGACY_T_MIN;
        saved_config.lsb.t_max = DM4310_LEGACY_T_MAX;
        break;
    case DM_6006:
        saved_config.lsb.p_min = DM6006_P_MIN;
        saved_config.lsb.p_max = DM6006_P_MAX;
        saved_config.lsb.v_min = DM6006_V_MIN;
        saved_config.lsb.v_max = DM6006_V_MAX;
        saved_config.lsb.kp_min = DM6006_KP_MIN;
        saved_config.lsb.kp_max = DM6006_KP_MAX;
        saved_config.lsb.kd_min = DM6006_KD_MIN;
        saved_config.lsb.kd_max = DM6006_KD_MAX;
        saved_config.lsb.t_min = DM6006_T_MIN;
        saved_config.lsb.t_max = DM6006_T_MAX;
        break;
    case DM_8009:
        if (saved_config.lsb.p_max > saved_config.lsb.p_min) {
            break;  /* 调用方已给出 LSB，不覆盖 */
        }
        saved_config.lsb.p_min = DM8009_P_MIN;
        saved_config.lsb.p_max = DM8009_P_MAX;
        saved_config.lsb.v_min = DM8009_V_MIN;
        saved_config.lsb.v_max = DM8009_V_MAX;
        saved_config.lsb.kp_min = DM8009_KP_MIN;
        saved_config.lsb.kp_max = DM8009_KP_MAX;
        saved_config.lsb.kd_min = DM8009_KD_MIN;
        saved_config.lsb.kd_max = DM8009_KD_MAX;
        saved_config.lsb.t_min = DM8009_T_MIN;
        saved_config.lsb.t_max = DM8009_T_MAX;
        break;
    case DM_6248:
        if (saved_config.lsb.p_max > saved_config.lsb.p_min) {
            break;  /* 调用方已给出 LSB，不覆盖 */
        }
        saved_config.lsb.p_min = DM6248_P_MIN;
        saved_config.lsb.p_max = DM6248_P_MAX;
        saved_config.lsb.v_min = DM6248_V_MIN;
        saved_config.lsb.v_max = DM6248_V_MAX;
        saved_config.lsb.kp_min = DM6248_KP_MIN;
        saved_config.lsb.kp_max = DM6248_KP_MAX;
        saved_config.lsb.kd_min = DM6248_KD_MIN;
        saved_config.lsb.kd_max = DM6248_KD_MAX;
        saved_config.lsb.t_min = DM6248_T_MIN;
        saved_config.lsb.t_max = DM6248_T_MAX;
        break;
    default:
        return;
    }

    memset(motor, 0, sizeof(*motor));
    motor->motor_config = saved_config;
    float gear_ratio = saved_config.motor_type == DM_4310 ? DM4310_GEAR_RATIO :
                       saved_config.motor_type == DM_4340 ? DM4340_GEAR_RATIO :
                       saved_config.motor_type == DM_8009 ? DM8009_GEAR_RATIO :
                       saved_config.motor_type == DM_6248 ? DM6248_GEAR_RATIO :
                                                            DM6006_GEAR_RATIO;
    Motor_BaseInit(&motor->base, can, config->zero_point, config->inverse, gear_ratio);
    motor->base.motorcmd.control_mode = config->control_mode;
    motor->base.feedback_id = config->feedback_id;
    motor->base.motorops.mit_position = DMMotor_MitPosition;
    motor->base.motorops.enable = DMMotor_SendEnable;
    motor->base.motorops.disable = DMMotor_SendDisable;
    motor->base.motorops.protect = DMMotor_SendDisable;
    motor->base.motorops.sendcommand = DMMotor_SendFromBase;
    motor->base.motorops.clearerror = DMMotor_SendClearError;
    motor->base.motorops.getfeedback = DMMotor_FeedbackFromBase;
}

void DMMotor_SendCommand(DMMotor_t *motor)
{
    uint8_t data[8] = {0};
    uint16_t id;
    const LSB *limits;
    const MotorCmd_t *command;

    limits = &motor->motor_config.lsb;
    command = &motor->base.motorcmd;
    switch (command->control_mode) {
    case MODE_TORQUE:
    case MODE_MIT: {
        bool torque_only = command->control_mode == MODE_TORQUE;
        float target_position = torque_only ? 0.0f : command->position;
        float target_velocity = torque_only ? 0.0f : command->velocity;
        float target_kp = torque_only ? 0.0f : command->kp;
        float target_kd = torque_only ? 0.0f : command->kd;
        float target_torque = motor->base.inverse ? -command->torque :
                              command->torque;
        uint16_t position = DMMotor_Encode(target_position, limits->p_min,
                                  limits->p_max, 16U);
        uint16_t velocity = DMMotor_Encode(target_velocity, limits->v_min,
                                  limits->v_max, 12U);
        uint16_t kp = DMMotor_Encode(target_kp, limits->kp_min, limits->kp_max, 12U);
        uint16_t kd = DMMotor_Encode(target_kd, limits->kd_min, limits->kd_max, 12U);
        uint16_t torque = DMMotor_Encode(target_torque, limits->t_min,
                                limits->t_max, 12U);
        data[0] = (uint8_t)(position >> 8);
        data[1] = (uint8_t)position;
        data[2] = (uint8_t)(velocity >> 4);
        data[3] = (uint8_t)((velocity << 4) | (kp >> 8));
        data[4] = (uint8_t)kp;
        data[5] = (uint8_t)(kd >> 4);
        data[6] = (uint8_t)((kd << 4) | (torque >> 8));
        data[7] = (uint8_t)torque;
        id = motor->motor_config.motor_id;
        break;
    }
    case MODE_POSITION:
        memcpy(data, &command->position, sizeof(float));
        memcpy(data + 4, &command->velocity, sizeof(float));
        id = motor->motor_config.motor_id + 0x100U;
        break;
    case MODE_VELOCITY:
        memcpy(data, &command->velocity, sizeof(float));
        id = motor->motor_config.motor_id + 0x200U;
        break;
    default:
        return;
    }
    DMMotor_SendFrame(motor, id, data);
}
