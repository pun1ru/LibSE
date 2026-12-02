#include "RSMotor.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define RS_CMD_MOTION_CONTROL       0x01U
#define RS_CMD_FEEDBACK             0x02U
#define RS_CMD_ENABLE               0x03U
#define RS_CMD_STOP                 0x04U
#define RS_CMD_INDEX_READ           0x11U
#define RS_CMD_INDEX_WRITE          0x12U
#define RS_CMD_FAULT                0x15U
#define RS_CMD_ACTIVE_REPORT        0x18U

#define RS_PARAM_RUN_MODE           0x7005U
#define RS_PARAM_IQ_REF             0x7006U
#define RS_PARAM_SPEED_REF          0x700AU
#define RS_PARAM_LOC_REF            0x7016U
#define RS_PARAM_MECH_POS           0x7019U

#define RS_RUN_MODE_MOTION          0U
#define RS_RUN_MODE_VELOCITY        2U
#define RS_RUN_MODE_CURRENT         3U
#define RS_RUN_MODE_POSITION_CSP    5U

#define RS_MODE_NOT_CONFIGURED      ((int8_t)-1)
#define RS_FEEDBACK_ID_MASK         0x0000FF00UL

typedef struct {
    float position_min;
    float position_max;
    float velocity_min;
    float velocity_max;
    float torque_min;
    float torque_max;
    float current_limit;
} RSModelParam_t;

static const RSModelParam_t rs_model_params[] = {
    [RS03] = {
        RS03_POSITION_MIN, RS03_POSITION_MAX,
        RS03_VELOCITY_MIN, RS03_VELOCITY_MAX,
        RS03_TORQUE_MIN, RS03_TORQUE_MAX,
        RS03_CURRENT_LIMIT,
    },
    [RS04] = {
        RS04_POSITION_MIN, RS04_POSITION_MAX,
        RS04_VELOCITY_MIN, RS04_VELOCITY_MAX,
        RS04_TORQUE_MIN, RS04_TORQUE_MAX,
        RS04_CURRENT_LIMIT,
    },
};

static float RSMotor_Limit(float value, float min, float max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }
    return value;
}

static uint16_t RSMotor_Encode(float value, float min, float max)
{
    value = RSMotor_Limit(value, min, max);
    return (uint16_t)lroundf((value - min) * (float)RS_ENCODER_RANGE /
                             (max - min));
}

static float RSMotor_Decode(uint16_t value, float min, float max)
{
    return (float)value * (max - min) / (float)RS_ENCODER_RANGE + min;
}

static uint32_t RSMotor_CommandId(const RSMotor_t *motor, uint8_t type,
                                  uint16_t data2)
{
    return ((uint32_t)type << 24U) |
           ((uint32_t)data2 << 8U) |
           motor->motor_config.motor_id;
}

static void RSMotor_SendFrame(RSMotor_t *motor, uint32_t id,
                              const uint8_t data[8])
{
    (void)CANTransmit_EnqueueExtended(motor->base.can, id, data);
}

static void RSMotor_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
}

static void RSMotor_WriteFloat(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    data[0] = (uint8_t)bits;
    data[1] = (uint8_t)(bits >> 8U);
    data[2] = (uint8_t)(bits >> 16U);
    data[3] = (uint8_t)(bits >> 24U);
}

static float RSMotor_ReadFloat(const uint8_t *data)
{
    uint32_t bits = (uint32_t)data[0] |
                    ((uint32_t)data[1] << 8U) |
                    ((uint32_t)data[2] << 16U) |
                    ((uint32_t)data[3] << 24U);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static uint8_t RSMotor_RunMode(ControlMode_t mode)
{
    switch (mode) {
    case MODE_POSITION:
        return RS_RUN_MODE_POSITION_CSP;
    case MODE_VELOCITY:
        return RS_RUN_MODE_VELOCITY;
    case MODE_CURRENT:
        return RS_RUN_MODE_CURRENT;
    case MODE_TORQUE:
    case MODE_MIT:
    default:
        return RS_RUN_MODE_MOTION;
    }
}

static void RSMotor_SendStop(RSMotor_t *motor, bool clear_fault)
{
    uint8_t data[8] = {0};
    if (clear_fault) {
        data[0] = 1U;
    }
    RSMotor_SendFrame(motor,
                      RSMotor_CommandId(motor, RS_CMD_STOP,
                                        motor->motor_config.master_id),
                      data);
}

static void RSMotor_WriteIndex(RSMotor_t *motor, uint16_t index,
                               const uint8_t payload[4])
{
    uint8_t data[8] = {0};
    RSMotor_WriteU16(data, index);
    if (payload != NULL) {
        memcpy(&data[4], payload, 4U);
    }
    RSMotor_SendFrame(motor,
                      RSMotor_CommandId(motor, RS_CMD_INDEX_WRITE,
                                        motor->motor_config.master_id),
                      data);
}

static void RSMotor_WriteRunMode(RSMotor_t *motor, ControlMode_t mode)
{
    uint8_t payload[4] = {RSMotor_RunMode(mode), 0U, 0U, 0U};
    RSMotor_WriteIndex(motor, RS_PARAM_RUN_MODE, payload);
}

static void RSMotor_WriteFloatIndex(RSMotor_t *motor, uint16_t index,
                                    float value)
{
    uint8_t payload[4];
    RSMotor_WriteFloat(payload, value);
    RSMotor_WriteIndex(motor, index, payload);
}

static void RSMotor_ReadIndex(RSMotor_t *motor, uint16_t index)
{
    uint8_t data[8] = {0};
    RSMotor_WriteU16(data, index);
    RSMotor_SendFrame(motor,
                      RSMotor_CommandId(motor, RS_CMD_INDEX_READ,
                                        motor->motor_config.master_id),
                      data);
}

static void RSMotor_UpdatePosition(RSMotor_t *motor, float position_rad,
                                   uint16_t encoder)
{
    Feedback_t *feedback = &motor->base.feedback;
    float absolute_rad = position_rad;

    while (absolute_rad > MOTOR_PI) {
        absolute_rad -= MOTOR_TWO_PI;
    }
    while (absolute_rad <= -MOTOR_PI) {
        absolute_rad += MOTOR_TWO_PI;
    }

    feedback->encoder = encoder;
    feedback->abs_angle_rad = absolute_rad;
    feedback->abs_angle_deg = absolute_rad * MOTOR_RAD_TO_DEG;
    feedback->multi_angle_rad = position_rad;
    feedback->multi_angle_deg = position_rad * MOTOR_RAD_TO_DEG;
    motor->base.last_abs_angle_rad = absolute_rad;
    motor->base.feedback_angle_valid = 1U;
}

static MotorStatus_t RSMotor_FaultStatus(uint32_t fault)
{
    if ((fault & (1UL << 16U)) != 0U) {
        return MOTOR_UNDERVOLTAGE;
    }
    if ((fault & (1UL << 18U)) != 0U) {
        return MOTOR_COIL_OVERTEMP;
    }
    if ((fault & (1UL << 17U)) != 0U) {
        return MOTOR_FAULT;
    }
    if ((fault & (1UL << 20U)) != 0U) {
        return MOTOR_OVERLOAD;
    }
    if (fault != 0U) {
        return MOTOR_FAULT;
    }
    return MOTOR_ENABLED;
}

static void RSMotor_Enable(Motor_t *base)
{
    RSMotor_t *motor = (RSMotor_t *)base;
    uint8_t data[8] = {0};

    RSMotor_SendStop(motor, false);
    RSMotor_WriteRunMode(motor, motor->base.motorcmd.control_mode);
    RSMotor_SendFrame(motor,
                      RSMotor_CommandId(motor, RS_CMD_ENABLE,
                                        motor->motor_config.master_id),
                      data);
    motor->active_control_mode = (int8_t)motor->base.motorcmd.control_mode;
}

static void RSMotor_Disable(Motor_t *base)
{
    RSMotor_t *motor = (RSMotor_t *)base;
    RSMotor_SendStop(motor, false);
    motor->active_control_mode = RS_MODE_NOT_CONFIGURED;
    motor->base.feedback.status = MOTOR_DISABLED;
}

static void RSMotor_Protect(Motor_t *base)
{
    RSMotor_t *motor = (RSMotor_t *)base;
    RSMotor_SendStop(motor, false);
    motor->active_control_mode = RS_MODE_NOT_CONFIGURED;
}

static void RSMotor_ClearError(Motor_t *base)
{
    RSMotor_t *motor = (RSMotor_t *)base;
    RSMotor_SendStop(motor, true);
    motor->active_control_mode = RS_MODE_NOT_CONFIGURED;
    motor->base.feedback.error_id = 0U;
    motor->base.feedback.status = MOTOR_DISABLED;
}

static void RSMotor_SendFromBase(Motor_t *base)
{
    RSMotor_SendCommand((RSMotor_t *)base);
}

static void RSMotor_RequestFromBase(Motor_t *base)
{
    RSMotor_RequestFeedback((RSMotor_t *)base);
}

static void RSMotor_FeedbackFromBase(Motor_t *base, const uint8_t *data,
                                     uint32_t rec_id)
{
    RSMotor_Feedback((RSMotor_t *)base, data, rec_id);
}

void RSMotor_Init(RSMotor_t *motor, FDCAN_HandleTypeDef *can,
                  const RSMotorConfig_t *config)
{
    memset(motor, 0, sizeof(*motor));
    if (config == NULL ||
        config->model > RS04 ||
        config->motor_id == 0U ||
        config->motor_id > RS_CAN_ID_MOTOR_MAX ||
        config->master_id > RS_CAN_ID_MASTER_MAX) {
        motor->base.feedback.status = MOTOR_FAULT;
        motor->active_control_mode = RS_MODE_NOT_CONFIGURED;
        return;
    }

    motor->motor_config = *config;
    motor->feedback_id = ((uint32_t)RS_CMD_FEEDBACK << 24U) |
                         ((uint32_t)config->motor_id << 8U) |
                         config->master_id;
    motor->active_control_mode = RS_MODE_NOT_CONFIGURED;

    Motor_BaseInit(&motor->base, can, config->zero_point, config->inverse,
                   RS_GEAR_RATIO);
    motor->base.motorcmd.control_mode = config->control_mode;
    motor->base.feedback_id = motor->feedback_id;
    motor->base.feedback_id_mask = RS_FEEDBACK_ID_MASK;
    motor->base.motorops.enable = RSMotor_Enable;
    motor->base.motorops.disable = RSMotor_Disable;
    motor->base.motorops.protect = RSMotor_Protect;
    motor->base.motorops.sendcommand = RSMotor_SendFromBase;
    motor->base.motorops.requestfeedback = RSMotor_RequestFromBase;
    motor->base.motorops.clearerror = RSMotor_ClearError;
    motor->base.motorops.getfeedback = RSMotor_FeedbackFromBase;
}

void RSMotor_SendCommand(RSMotor_t *motor)
{
    const RSModelParam_t *limits = &rs_model_params[motor->motor_config.model];
    const MotorCmd_t *command = &motor->base.motorcmd;
    uint8_t data[8] = {0};

    if (motor->active_control_mode != (int8_t)command->control_mode) {
        RSMotor_SendStop(motor, false);
        RSMotor_WriteRunMode(motor, command->control_mode);
        motor->active_control_mode = (int8_t)command->control_mode;
        return;
    }

    switch (command->control_mode) {
    case MODE_MIT:
    case MODE_TORQUE:
    {
        bool torque_only = command->control_mode == MODE_TORQUE;
        float position = torque_only ? 0.0f : command->position;
        float velocity = torque_only ? 0.0f : command->velocity;
        float kp = torque_only ? 0.0f : command->kp;
        float kd = torque_only ? 0.0f : command->kd;
        float torque = motor->base.inverse ? -command->torque :
                       command->torque;
        uint16_t position_raw = RSMotor_Encode(position,
                                               limits->position_min,
                                               limits->position_max);
        uint16_t velocity_raw = RSMotor_Encode(velocity,
                                               limits->velocity_min,
                                               limits->velocity_max);
        uint16_t kp_raw = RSMotor_Encode(kp, RS_KP_MIN, RS_KP_MAX);
        uint16_t kd_raw = RSMotor_Encode(kd, RS_KD_MIN, RS_KD_MAX);
        uint16_t torque_raw = RSMotor_Encode(torque, limits->torque_min,
                                             limits->torque_max);

        data[0] = (uint8_t)(position_raw >> 8U);
        data[1] = (uint8_t)position_raw;
        data[2] = (uint8_t)(velocity_raw >> 8U);
        data[3] = (uint8_t)velocity_raw;
        data[4] = (uint8_t)(kp_raw >> 8U);
        data[5] = (uint8_t)kp_raw;
        data[6] = (uint8_t)(kd_raw >> 8U);
        data[7] = (uint8_t)kd_raw;
        RSMotor_SendFrame(motor,
                          RSMotor_CommandId(motor, RS_CMD_MOTION_CONTROL,
                                            torque_raw),
                          data);
        break;
    }
    case MODE_POSITION:
        RSMotor_WriteFloatIndex(motor, RS_PARAM_LOC_REF,
                                command->position);
        break;
    case MODE_VELOCITY:
        RSMotor_WriteFloatIndex(motor, RS_PARAM_SPEED_REF,
                                RSMotor_Limit(command->velocity,
                                              limits->velocity_min,
                                              limits->velocity_max));
        break;
    case MODE_CURRENT:
        RSMotor_WriteFloatIndex(motor, RS_PARAM_IQ_REF,
                                motor->base.inverse ?
                                -RSMotor_Limit(command->current,
                                               -limits->current_limit,
                                               limits->current_limit) :
                                RSMotor_Limit(command->current,
                                              -limits->current_limit,
                                              limits->current_limit));
        break;
    default:
        break;
    }
}

void RSMotor_RequestFeedback(RSMotor_t *motor)
{
    RSMotor_ReadIndex(motor, RS_PARAM_MECH_POS);
}

void RSMotor_Feedback(RSMotor_t *motor, const uint8_t data[8],
                      uint32_t rec_id)
{
    uint8_t type = (uint8_t)((rec_id >> 24U) & 0x1FU);
    uint8_t motor_id = (uint8_t)((rec_id >> 8U) & 0xFFU);
    Feedback_t *feedback = &motor->base.feedback;
    const RSModelParam_t *limits = &rs_model_params[motor->motor_config.model];

    if (motor_id != motor->motor_config.motor_id || data == NULL) {
        return;
    }

    if (type == RS_CMD_INDEX_READ) {
        uint16_t index = (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
        if ((rec_id & 0x0000FF00U) ==
            ((uint32_t)motor->motor_config.motor_id << 8U)) {
            if (index == RS_PARAM_MECH_POS) {
                float zero_rad = RSMotor_Decode(
                    motor->base.zero_point, limits->position_min,
                    limits->position_max);
                RSMotor_UpdatePosition(motor,
                                       RSMotor_ReadFloat(&data[4]) - zero_rad,
                                       feedback->encoder);
                feedback->timestamp++;
            }
        }
        return;
    }

    if (type == RS_CMD_FAULT) {
        uint32_t fault = (uint32_t)data[0] |
                         ((uint32_t)data[1] << 8U) |
                         ((uint32_t)data[2] << 16U) |
                         ((uint32_t)data[3] << 24U);
        feedback->error_id = fault > 0xFFU ? 0xFFU : (uint8_t)fault;
        feedback->status = RSMotor_FaultStatus(fault);
        feedback->timestamp++;
        return;
    }

    if (type != RS_CMD_FEEDBACK && type != RS_CMD_ACTIVE_REPORT) {
        return;
    }

    uint16_t position_raw = ((uint16_t)data[0] << 8U) | data[1];
    uint16_t velocity_raw = ((uint16_t)data[2] << 8U) | data[3];
    uint16_t torque_raw = ((uint16_t)data[4] << 8U) | data[5];
    uint16_t temperature_raw = ((uint16_t)data[6] << 8U) | data[7];
    uint32_t fault = (rec_id >> 16U) & 0x3FU;
    uint8_t run_state = (uint8_t)((rec_id >> 22U) & 0x03U);
    float position_rad = RSMotor_Decode(
        position_raw, limits->position_min, limits->position_max);
    float zero_rad = RSMotor_Decode(
        motor->base.zero_point, limits->position_min, limits->position_max);

    RSMotor_UpdatePosition(motor, position_rad - zero_rad, position_raw);
    feedback->omega_rads = RSMotor_Decode(
        velocity_raw, limits->velocity_min, limits->velocity_max);
    feedback->velocity_rpm = feedback->omega_rads * MOTOR_RADS_TO_RPM;
    feedback->torque_nm = RSMotor_Decode(
        torque_raw, limits->torque_min, limits->torque_max);
    feedback->temp = (float)temperature_raw / 10.0f;
    feedback->error_id = fault > 0xFFU ? 0xFFU : (uint8_t)fault;
    if (fault != 0U) {
        feedback->status = RSMotor_FaultStatus(fault);
    } else if (run_state == 0U && type == RS_CMD_FEEDBACK) {
        feedback->status = MOTOR_DISABLED;
    } else {
        feedback->status = MOTOR_ENABLED;
    }
    feedback->timestamp++;
}
