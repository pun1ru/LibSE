#include "arm_kinematics.h"

#include <math.h>
#include <string.h>

#include "position_tran.h"

static void Arm_UpdateMotorOmega(Arm_t *arm, uint8_t joint)
{
    ArmOmegaDiffState_t *state = &arm->omega_diff[joint];
    const Motor_t *motor = arm->config.motor.joint[joint];
    const float current_deg = arm->observer.motor_deg[joint];

    if (motor->feedback_angle_valid == 0U || !isfinite(current_deg))
    {
        state->last_deg = 0.0f;
        state->filtered_omega_dps = 0.0f;
        state->count = 0U;
        state->ready = 0U;
        state->filter_ready = 0U;
        arm->observer.motor_omega_dps[joint] = 0.0f;
        return;
    }

    if (state->ready == 0U)
    {
        state->last_deg = current_deg;
        state->count = 0U;
        state->ready = 1U;
        arm->observer.motor_omega_dps[joint] = 0.0f;
        return;
    }

    ++state->count;
    if (state->count < ARM_OMEGA_DIFF_CYCLES)
    {
        return;
    }

    const float window_s = (float)state->count * arm->config.param.traj.cycle_s;
    const float raw_velocity_dps = (current_deg - state->last_deg) / window_s;
    if (isfinite(raw_velocity_dps))
    {
        float alpha = arm->config.param.friction.speed_filter_alpha[joint];

        if (!(alpha >= 0.0f && alpha < 1.0f))
        {
            alpha = 0.0f;
        }
        if (state->filter_ready == 0U)
        {
            state->filtered_omega_dps = raw_velocity_dps;
            state->filter_ready = 1U;
        }
        else
        {
            state->filtered_omega_dps =
                alpha * state->filtered_omega_dps +
                (1.0f - alpha) * raw_velocity_dps;
        }
        arm->observer.motor_omega_dps[joint] = state->filtered_omega_dps;
    }
    else
    {
        state->filtered_omega_dps = 0.0f;
        state->filter_ready = 0U;
        arm->observer.motor_omega_dps[joint] = 0.0f;
    }
    state->last_deg = current_deg;
    state->count = 0U;
}

/*--------------------------------------零点标定--------------------------------------*/
bool Arm_CalibrateZero(Arm_t *arm)
{
    /* 没收到过反馈的电机 encoder 还是初值，用它标定会得到错误零点，先全部检查再写 */
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        if (arm->config.motor.joint[i]->feedback.status == MOTOR_NO_FEEDBACK)
        {
            return false;
        }
    }

    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        Motor_t *motor = arm->config.motor.joint[i];

        motor->zero_point = motor->feedback.encoder;
        arm->config.param.zero_point[i] = motor->zero_point;
    }
    return true;
}

/*--------------------------------------正运动学--------------------------------------*/
void Arm_UpdateJointAngle(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        Motor_t *motor = arm->config.motor.joint[i];
        /* 标定时没填（0）按 +1 处理，避免忘记配置时关节角恒为 0 */
        const int8_t sign = arm->config.param.direction[i];
        const float direction = sign < 0 ? -1.0f : 1.0f;

        Motor_UpdateFeedbackStatus(motor);
        arm->observer.joint_abs_deg[i] = direction * motor->feedback.abs_angle_deg;
        arm->observer.motor_deg[i] = direction * motor->feedback.multi_angle_deg;
        arm->observer.joint_deg[i] = arm->observer.motor_deg[i];
        /* motor_deg 已按 direction 折算，差速结果直接用于速度环和摩擦前馈 */
        Arm_UpdateMotorOmega(arm, i);
        arm->observer.joint_omega_dps[i] = arm->observer.motor_omega_dps[i];
    }

    /* Differential wrist: q6 = q5 + q6, using the zeroed and direction-mapped
     * motor angles. User-facing joint numbers are 1-based. */
    if (arm->config.param.use_differential &&
        arm->config.param.joint_count > ARM_J5)
    {
        arm->observer.joint_abs_deg[ARM_J5] =
            arm->observer.joint_abs_deg[ARM_J4] +
            arm->observer.joint_abs_deg[ARM_J5];
        arm->observer.joint_deg[ARM_J5] =
            arm->observer.joint_deg[ARM_J4] +
            arm->observer.joint_deg[ARM_J5];
        arm->observer.joint_omega_dps[ARM_J5] =
            arm->observer.motor_omega_dps[ARM_J4] +
            arm->observer.motor_omega_dps[ARM_J5];
    }
}

/* 关节目标 -> 电机目标，Arm_UpdateJointAngle 的反向：差速腕下 q6 = m5 + m6，所以 m6 = q6 - q5。
 * 只换算限速后的 target_cmd_deg，不动限位，限位仍在关节空间 */
void Arm_JointTargetToMotor(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        arm->joint_ctrl[i].motor_target_deg = arm->joint_ctrl[i].target_cmd_deg;
    }

    if (arm->config.param.use_differential &&
        arm->config.param.joint_count > ARM_J5)
    {
        arm->joint_ctrl[ARM_J5].motor_target_deg =
            arm->joint_ctrl[ARM_J5].target_cmd_deg -
            arm->joint_ctrl[ARM_J4].target_cmd_deg;
    }
}

void Arm_ForwardKinematics(Arm_t *arm)
{
    DH_ForwardKinematics(arm->config.param.dh, arm->observer.joint_deg, arm->config.param.joint_count,
                         arm->observer.end_to_base);
    Trans4_Mul(arm->observer.end_to_base, (const float (*)[4])arm->config.param.end_to_tcp,
               arm->observer.tcp_to_base);
}

void Arm_ExtractPose(Arm_t *arm)
{
    ArmObserver_t *obs = &arm->observer;
    float rotation[3][3];
    float euler_rad[ARM_VECTOR_DIM];

    Trans4_GetPos(obs->tcp_to_base, obs->tcp_position_m);
    Trans4_GetRotation(obs->tcp_to_base, rotation);
    Matrix_ToEuler(rotation, euler_rad);
    for (uint8_t i = 0U; i < ARM_VECTOR_DIM; ++i)
    {
        obs->tcp_euler_deg[i] = euler_rad[i] * MOTOR_RAD_TO_DEG;
    }
}

void Arm_EndPoseToTcp(const Arm_t *arm, const float end_pose[4][4], float tcp_pose[4][4])
{
    Trans4_Mul(end_pose, arm->config.param.end_to_tcp, tcp_pose);
}

void Arm_TcpTargetToEnd(const Arm_t *arm, const float tcp_target[4][4], float end_target[4][4])
{
    float tcp_to_end[4][4];

    Trans4_Inverse(arm->config.param.end_to_tcp, tcp_to_end);
    Trans4_Mul(tcp_target, tcp_to_end, end_target);
}

bool Arm_GetIkTargetTcpPose(const Arm_t *arm, float position_m[3], float euler_deg[3])
{
    float tcp_target[4][4];
    float rotation[3][3];
    float euler_rad[3];

    if (arm == NULL || position_m == NULL || euler_deg == NULL ||
        arm->ik.active == 0U)
    {
        return false;
    }
    Trans4_Mul(arm->ik.target, arm->config.param.end_to_tcp, tcp_target);
    Trans4_GetPos(tcp_target, position_m);
    Trans4_GetRotation(tcp_target, rotation);
    Matrix_ToEuler(rotation, euler_rad);
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        euler_deg[i] = euler_rad[i] * MOTOR_RAD_TO_DEG;
        if (!isfinite(position_m[i]) || !isfinite(euler_deg[i]))
        {
            return false;
        }
    }
    return true;
}
