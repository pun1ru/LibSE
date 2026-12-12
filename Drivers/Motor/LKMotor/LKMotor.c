#include "LKMotor.h"

#include <math.h>
#include <string.h>

#define LK_CMD_MOTOR_OFF           0x80U
#define LK_CMD_MOTOR_STOP          0x81U
#define LK_CMD_MOTOR_RUN           0x88U
#define LK_CMD_CLEAR_ERROR         0x9BU
#define LK_CMD_READ_ERROR          0x9AU
#define LK_CMD_READ_STATE          0x9CU
#define LK_CMD_READ_MULTI_ANGLE    0x92U
#define LK_CMD_READ_SINGLE_ANGLE   0x94U
#define LK_CMD_IQ_CONTROL          0xA1U
#define LK_CMD_SPEED_CONTROL       0xA2U
#define LK_CMD_POSITION_CONTROL    0xA3U
#define LK_CMD_POSITION_LIMITED    0xA4U
#define LK_ANGLE_LSB_PER_TURN      36000LL
#define LK_DPS_TO_RPM              (60.0f / 360.0f)
#define LK_POSITION_STATE2_POLL_DIV     50U
#define LK_POSITION_ERROR_POLL_DIV      100U
#define LK_POSITION_DEFAULT_OUTPUT_DPS  30.0f
#define LK_ERROR_UNDERVOLTAGE      (1U << 0U)
#define LK_ERROR_OVERVOLTAGE       (1U << 1U)
#define LK_ERROR_MOS_OVERTEMP      (1U << 2U)
#define LK_ERROR_COIL_OVERTEMP     (1U << 3U)
#define LK_ERROR_OVERCURRENT       (1U << 4U)
#define LK_ERROR_COMM_LOST         (1U << 7U)
#define LK_MOTOR_OFF_STATE         0x10U

typedef struct {
    float current_per_lsb;      /* iq 的 A/LSB，MG 66/4096，MF 33/4096 */
    float torque_constant;      /* 电机侧扭矩常数 N*m/A；反馈力矩再乘减速比换算到输出轴 */
    float gear_ratio;
    float iq_per_output_nm;     /* 1 N*m 输出轴力矩对应的 iq 原始值，已包含减速比 */
} LKModelParam_t;

#define LK_IQ_PER_OUTPUT_NM(torque_constant, current_per_lsb, gear_ratio) \
    (1.0f / ((torque_constant) * (current_per_lsb) * (gear_ratio)))

/* 扭矩常数取选型册规格表，为电机侧 N*m/A；反馈力矩乘减速比换算到输出轴 */
static const LKModelParam_t lkModelParams[LK_MODEL_COUNT] =
{
    [LK_MG6012E_I8] = {LK_MG_CURRENT_PER_LSB, LK_MG6012E_I8_TORQUE_CONSTANT,
                       LK_MG6012E_I8_GEAR_RATIO,
                       LK_IQ_PER_OUTPUT_NM(LK_MG6012E_I8_TORQUE_CONSTANT,
                                           LK_MG_CURRENT_PER_LSB,
                                           LK_MG6012E_I8_GEAR_RATIO)},
    [LK_MG5010E_I10] = {LK_MG_CURRENT_PER_LSB, LK_MG5010E_I10_TORQUE_CONSTANT,
                        LK_MG5010E_I10_GEAR_RATIO,
                        LK_IQ_PER_OUTPUT_NM(LK_MG5010E_I10_TORQUE_CONSTANT,
                                            LK_MG_CURRENT_PER_LSB,
                                            LK_MG5010E_I10_GEAR_RATIO)},
    [LK_MF4015] = {LK_MF_CURRENT_PER_LSB, LK_MF4015_TORQUE_CONSTANT,
                   LK_MF4015_GEAR_RATIO,
                   LK_IQ_PER_OUTPUT_NM(LK_MF4015_TORQUE_CONSTANT,
                                       LK_MF_CURRENT_PER_LSB,
                                       LK_MF4015_GEAR_RATIO)},
    [LK_MF4005_25T] = {LK_MF_CURRENT_PER_LSB, LK_MF4005_25T_TORQUE_CONSTANT,
                       LK_MF4005_GEAR_RATIO,
                       LK_IQ_PER_OUTPUT_NM(LK_MF4005_25T_TORQUE_CONSTANT,
                                           LK_MF_CURRENT_PER_LSB,
                                           LK_MF4005_GEAR_RATIO)},
    [LK_MG8016_I6] = {LK_MG8016_I6_CURRENT_PER_LSB, LK_MG8016_I6_TORQUE_CONSTANT,
                      LK_MG8016_I6_GEAR_RATIO,
                      LK_IQ_PER_OUTPUT_NM(LK_MG8016_I6_TORQUE_CONSTANT,
                                          LK_MG8016_I6_CURRENT_PER_LSB,
                                          LK_MG8016_I6_GEAR_RATIO)},
    [LK_MF4005_40T] = {LK_MF_CURRENT_PER_LSB, LK_MF4005_40T_TORQUE_CONSTANT,
                       LK_MF4005_GEAR_RATIO,
                       LK_IQ_PER_OUTPUT_NM(LK_MF4005_40T_TORQUE_CONSTANT,
                                           LK_MF_CURRENT_PER_LSB,
                                           LK_MF4005_GEAR_RATIO)},
};

static uint16_t LKMotor_ReadU16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static int16_t LKMotor_ReadS16(const uint8_t *data)
{
    return (int16_t)LKMotor_ReadU16(data);
}

static void LKMotor_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static void LKMotor_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static float LKMotor_Limit(float value, float limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

static void LKMotor_SendFrame(LKMotor_t *motor, const uint8_t data[8])
{
    (void)CANTransmit_Enqueue(motor->base.can,
                              (uint16_t)(LK_CAN_COMMAND_ID_BASE + motor->motor_config.motor_id),
                              data);
}

static void LKMotor_SendSimple(Motor_t *base, uint8_t command)
{
    LKMotor_t *motor = (LKMotor_t *)base;
    uint8_t data[8] = {0};
    data[0] = command;
    LKMotor_SendFrame(motor, data);
}

static void LKMotor_ScheduleFeedback(LKMotor_t *motor)
{
    const uint32_t phase = motor->motor_config.motor_id;
    const uint32_t state2_phase = phase + 3U;
    const uint32_t error_phase = phase + 1U;
    uint8_t data[8] = {0};
    const uint32_t cycle = ++motor->position_poll_counter;

    /* Refresh position every cycle; state and error are lower-rate fields. */
    data[0] = LK_CMD_READ_MULTI_ANGLE;
    LKMotor_SendFrame(motor, data);

    if ((cycle % LK_POSITION_ERROR_POLL_DIV) ==
        (error_phase % LK_POSITION_ERROR_POLL_DIV))
    {
        data[0] = LK_CMD_READ_ERROR;
        LKMotor_SendFrame(motor, data);
    }
    else if ((cycle % LK_POSITION_STATE2_POLL_DIV) ==
             (state2_phase % LK_POSITION_STATE2_POLL_DIV))
    {
        data[0] = LK_CMD_READ_STATE;
        LKMotor_SendFrame(motor, data);
    }
}

static void LKMotor_UpdateAbsoluteFeedback(LKMotor_t *motor, int64_t angle_raw)
{
    Feedback_t *feedback = &motor->base.feedback;
    const float relative_motor_deg =
        (float)(angle_raw - motor->zero_angle_raw) *
        LK_ANGLE_DEGREE_PER_LSB;
    float absolute_deg = fmodf(relative_motor_deg, 360.0f);

    if (absolute_deg <= -180.0f)
    {
        absolute_deg += 360.0f;
    }
    else if (absolute_deg > 180.0f)
    {
        absolute_deg -= 360.0f;
    }

    feedback->multi_angle_deg = relative_motor_deg;
    feedback->multi_angle_rad = relative_motor_deg * MOTOR_DEG_TO_RAD;
    feedback->abs_angle_deg = absolute_deg;
    feedback->abs_angle_rad = absolute_deg * MOTOR_DEG_TO_RAD;
    if (feedback->status == MOTOR_NO_FEEDBACK)
    {
        feedback->status = MOTOR_ENABLED;
    }
    motor->base.multi_turn_count = 0;
    motor->base.last_abs_angle_rad = feedback->abs_angle_rad;
    motor->base.feedback_angle_valid = 1U;
}

static void LKMotor_Enable(Motor_t *base)
{
    LKMotor_SendSimple(base, LK_CMD_MOTOR_RUN);
}

static void LKMotor_Disable(Motor_t *base)
{
    LKMotor_SendSimple(base, LK_CMD_MOTOR_OFF);
}

static void LKMotor_Protect(Motor_t *base)
{
    LKMotor_SendSimple(base, LK_CMD_MOTOR_STOP);
}

static void LKMotor_ClearError(Motor_t *base)
{
    LKMotor_SendSimple(base, LK_CMD_CLEAR_ERROR);
}

static void LKMotor_SendFromBase(Motor_t *base)
{
    LKMotor_SendCommand((LKMotor_t *)base);
}

static void LKMotor_RequestFromBase(Motor_t *base)
{
    LKMotor_RequestFeedback((LKMotor_t *)base);
}

static void LKMotor_FeedbackFromBase(Motor_t *base, const uint8_t *data,
                                     uint32_t rec_id)
{
    LKMotor_Feedback((LKMotor_t *)base, data, rec_id);
}

void LKMotor_Init(LKMotor_t *motor, FDCAN_HandleTypeDef *can,
                  const LKMotorConfig_t *config)
{
    const LKModelParam_t *param = &lkModelParams[config->model];

    memset(motor, 0, sizeof(*motor));
    motor->motor_config = *config;
    motor->motor_config.feedback_id =
        (uint16_t)(LK_CAN_COMMAND_ID_BASE + config->motor_id);
    motor->zero_angle_raw =
        ((int64_t)config->zero_point * LK_ANGLE_LSB_PER_TURN +
         (int64_t)(LK_ENCODER_COUNTS / 2U)) /
        (int64_t)LK_ENCODER_COUNTS;
    Motor_BaseInit(&motor->base, can, config->zero_point, config->inverse, param->gear_ratio);
    motor->base.motorcmd.control_mode = config->control_mode;
    motor->base.feedback_id = motor->motor_config.feedback_id;
    motor->base.torque_constant = param->torque_constant;
    motor->base.motorops.enable = LKMotor_Enable;
    motor->base.motorops.disable = LKMotor_Disable;
    motor->base.motorops.protect = LKMotor_Protect;
    motor->base.motorops.sendcommand = LKMotor_SendFromBase;
    motor->base.motorops.requestfeedback = LKMotor_RequestFromBase;
    motor->base.motorops.clearerror = LKMotor_ClearError;
    motor->base.motorops.getfeedback = LKMotor_FeedbackFromBase;
}

void LKMotor_SendCommand(LKMotor_t *motor)
{
    const MotorCmd_t *command = &motor->base.motorcmd;
    uint8_t data[8] = {0};
    int32_t setpoint;

    switch (command->control_mode)
    {
    case MODE_CURRENT:
    case MODE_TORQUE:
    {
        /* 力矩模式：输出轴 N*m 按减速比和电机侧扭矩常数换成 iq */
        float iq = command->control_mode == MODE_TORQUE ?
                   command->torque * lkModelParams[motor->motor_config.model].iq_per_output_nm :
                   command->current;
        setpoint = (int32_t)LKMotor_Limit(motor->base.inverse ? -iq : iq,
                                          LK_IQ_COMMAND_LIMIT);
        data[0] = LK_CMD_IQ_CONTROL;
        data[4] = (uint8_t)setpoint;
        data[5] = (uint8_t)((uint32_t)setpoint >> 8);
        break;
    }
    case MODE_VELOCITY:
        /* Output-shaft rad/s -> motor-side 0.01 dps/LSB. */
        setpoint = (int32_t)((motor->base.inverse ? -1.0f : 1.0f) *
                             command->velocity * MOTOR_RAD_TO_DEG *
                             motor->base.gear_ratio *
                             LK_SPEED_COMMAND_SCALE);
        data[0] = LK_CMD_SPEED_CONTROL;
        LKMotor_WriteU32(&data[4], (uint32_t)setpoint);
        break;
    case MODE_POSITION:
    {
        const float target_motor_deg =
            command->position * MOTOR_RAD_TO_DEG;
        int64_t target_raw = motor->zero_angle_raw +
                             (int64_t)llroundf(target_motor_deg /
                                               LK_ANGLE_DEGREE_PER_LSB);
        float max_motor_speed_dps =
            fabsf(command->velocity * MOTOR_RAD_TO_DEG);

        if (!(max_motor_speed_dps >= 1.0f))
        {
            max_motor_speed_dps = LK_POSITION_DEFAULT_OUTPUT_DPS;
        }
        max_motor_speed_dps *= motor->base.gear_ratio;
        max_motor_speed_dps = LKMotor_Limit(max_motor_speed_dps, 65535.0f);

        if (target_raw > INT32_MAX)
        {
            target_raw = INT32_MAX;
        }
        else if (target_raw < INT32_MIN)
        {
            target_raw = INT32_MIN;
        }
        setpoint = (int32_t)target_raw;
        data[0] = LK_CMD_POSITION_LIMITED;
        LKMotor_WriteU16(&data[2], (uint16_t)lroundf(max_motor_speed_dps));
        LKMotor_WriteU32(&data[4], (uint32_t)setpoint);
        break;
    }
    default:
        return;
    }
    LKMotor_SendFrame(motor, data);
    /* 不能在所有控制模式后都调度反馈：力矩/电流帧后紧跟查询帧，
     * 不然 LK 的力矩控制会有问题。只有位置模式在这里主动刷新反馈。 */
    if (command->control_mode == MODE_POSITION)
    {
        LKMotor_ScheduleFeedback(motor);
    }
}

void LKMotor_RequestFeedback(LKMotor_t *motor)
{
    if (motor->base.motorcmd.control_mode == MODE_POSITION)
    {
        LKMotor_ScheduleFeedback(motor);
        return;
    }

    uint8_t data[8] = {0};
    data[0] = LK_CMD_READ_MULTI_ANGLE;
    LKMotor_SendFrame(motor, data);
}

void LKMotor_Feedback(LKMotor_t *motor, const uint8_t data[8], uint32_t rec_id)
{
    if (rec_id != motor->base.feedback_id)
    {
        return;
    }
    motor->last_feedback_id = rec_id;

    Feedback_t *feedback = &motor->base.feedback;
    switch (data[0])
    {
    case LK_CMD_READ_ERROR:
    case LK_CMD_CLEAR_ERROR:
        feedback->temp = (float)(int8_t)data[1];
        feedback->error_id = data[7];
        if ((data[7] & LK_ERROR_UNDERVOLTAGE) != 0U)
        {
            feedback->status = MOTOR_UNDERVOLTAGE;
        }
        else if ((data[7] & LK_ERROR_OVERVOLTAGE) != 0U)
        {
            feedback->status = MOTOR_OVERVOLTAGE;
        }
        else if ((data[7] & LK_ERROR_MOS_OVERTEMP) != 0U)
        {
            feedback->status = MOTOR_MOS_OVERTEMP;
        }
        else if ((data[7] & LK_ERROR_COIL_OVERTEMP) != 0U)
        {
            feedback->status = MOTOR_COIL_OVERTEMP;
        }
        else if ((data[7] & LK_ERROR_OVERCURRENT) != 0U)
        {
            feedback->status = MOTOR_OVERCURRENT;
        }
        else if ((data[7] & LK_ERROR_COMM_LOST) != 0U)
        {
            feedback->status = MOTOR_COMM_LOST;
        }
        else if (data[7] != 0U)
        {
            feedback->status = MOTOR_FAULT;
        }
        else
        {
            if (data[6] == LK_MOTOR_OFF_STATE)
            {
                feedback->status = MOTOR_DISABLED;
            }
            else if (motor->base.motorcmd.control_mode == MODE_POSITION &&
                     motor->base.feedback_angle_valid == 0U)
            {
                feedback->status = MOTOR_NO_FEEDBACK;
            }
            else
            {
                feedback->status = MOTOR_ENABLED;
            }
        }
        break;
    case LK_CMD_READ_STATE:
    case LK_CMD_IQ_CONTROL:
    case LK_CMD_SPEED_CONTROL:
    case LK_CMD_POSITION_CONTROL:
    case LK_CMD_POSITION_LIMITED:
    {
        int16_t iq = LKMotor_ReadS16(&data[2]);
        int16_t speed = LKMotor_ReadS16(&data[4]);
        uint16_t encoder = LKMotor_ReadU16(&data[6]);
        /* LK 回包的速度是转子侧转速（减速箱前），除以减速比换算到输出轴 */
        float speed_dps = (float)speed * LK_SPEED_DPS_PER_LSB / motor->base.gear_ratio;
        feedback->current = (float)iq * lkModelParams[motor->motor_config.model].current_per_lsb;
        feedback->torque_nm = feedback->current * motor->base.torque_constant *
                              motor->base.gear_ratio;
        feedback->velocity_rpm = speed_dps * LK_DPS_TO_RPM;
        feedback->omega_rads = speed_dps * MOTOR_DEG_TO_RAD;
        feedback->encoder = encoder;
        if (motor->base.motorcmd.control_mode != MODE_POSITION)
        {
            /* 16 位差值按有符号解释即落在 [-32768, 32767] */
            Motor_UpdateFeedbackAngle(
                &motor->base,
                (float)(int16_t)(uint16_t)(encoder - motor->base.zero_point) *
                MOTOR_TWO_PI / (float)LK_ENCODER_COUNTS);
        }
        feedback->temp = (float)(int8_t)data[1];
        if (motor->base.motorcmd.control_mode != MODE_POSITION &&
            feedback->status == MOTOR_NO_FEEDBACK)
        {
            feedback->status = MOTOR_ENABLED;
        }
        break;
    }
    case LK_CMD_READ_MULTI_ANGLE:
    {
        uint64_t raw = 0U;
        for (uint8_t index = 0U; index < 7U; ++index)
        {
            raw |= (uint64_t)data[index + 1U] << (index * 8U);
        }
        if ((raw & (1ULL << 55U)) != 0U)
        {
            raw |= 0xFF00000000000000ULL;
        }
        const int64_t angle_raw = (int64_t)raw;

        if (motor->base.motorcmd.control_mode == MODE_POSITION)
        {
            LKMotor_UpdateAbsoluteFeedback(motor, angle_raw);
            break;
        }

        int64_t single_turn_raw = angle_raw % LK_ANGLE_LSB_PER_TURN;
        if (single_turn_raw < 0)
        {
            single_turn_raw += LK_ANGLE_LSB_PER_TURN;
        }
        float angle_rad = (float)single_turn_raw * LK_ANGLE_DEGREE_PER_LSB *
                          MOTOR_DEG_TO_RAD;
        float zero_angle_rad = (float)motor->base.zero_point * MOTOR_TWO_PI /
                               (float)LK_ENCODER_COUNTS;
        Motor_UpdateFeedbackAngle(&motor->base, angle_rad - zero_angle_rad);
        if (feedback->status == MOTOR_NO_FEEDBACK)
        {
            feedback->status = MOTOR_ENABLED;
        }
        break;
    }
    case LK_CMD_READ_SINGLE_ANGLE:
    {
        if (motor->base.motorcmd.control_mode != MODE_POSITION)
        {
            uint32_t angle = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                             ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
            Motor_UpdateFeedbackAngle(
                &motor->base,
                (float)angle * LK_ANGLE_DEGREE_PER_LSB * MOTOR_DEG_TO_RAD -
                (float)motor->base.zero_point * MOTOR_TWO_PI /
                (float)LK_ENCODER_COUNTS);
            if (feedback->status == MOTOR_NO_FEEDBACK)
            {
                feedback->status = MOTOR_ENABLED;
            }
        }
        break;
    }
    default:
        return;
    }
    feedback->timestamp++;
}
