#include "arm.h"

#include <math.h>
#include <string.h>

#include "algorism.h"

#include "arm_ik.h"
#include "arm_jointctrl.h"
#include "arm_kinematics.h"

/* 重力算法的静态工作区按 ARM_GRAVITY_MAX_DOF 开，必须不小于 Arm 的关节数上限 */
_Static_assert(ARM_GRAVITY_MAX_DOF >= ARM_MAX_JOINTS, "arm_dynamics.h 的工作区上限必须不小于 ARM_MAX_JOINTS");

#define ARM_STATE_BIT(state)    (1U << (state))
#define ARM_MASTER_STATE_MASK   (ARM_STATE_BIT(ARM_PROTECTED) | ARM_STATE_BIT(ARM_ENABLE) | \
                                 ARM_STATE_BIT(ARM_FEEDBACK) | ARM_STATE_BIT(ARM_MASTER) | \
                                 ARM_STATE_BIT(ARM_HOST) | ARM_STATE_BIT(ARM_IK) | \
                                 ARM_STATE_BIT(ARM_POS_TEST) | ARM_STATE_BIT(ARM_TRAJ) | \
                                 ARM_STATE_BIT(ARM_TRAJ_CART) | ARM_STATE_BIT(ARM_SPD_TEST) | \
                                 ARM_STATE_BIT(ARM_FORCE_TEST) | ARM_STATE_BIT(ARM_AUTO1) | \
                                 ARM_STATE_BIT(ARM_AUTO2) | ARM_STATE_BIT(ARM_AUTO3) | \
                                 ARM_STATE_BIT(ARM_PRE_ENABLE))
#define ARM_SERVANT_STATE_MASK  (ARM_STATE_BIT(ARM_PROTECTED) | ARM_STATE_BIT(ARM_ENABLE) | \
                                 ARM_STATE_BIT(ARM_AUTO) | ARM_STATE_BIT(ARM_SERVANT) | \
                                 ARM_STATE_BIT(ARM_HOST) | ARM_STATE_BIT(ARM_IK) | \
                                 ARM_STATE_BIT(ARM_POS_TEST) | ARM_STATE_BIT(ARM_TRAJ) | \
                                 ARM_STATE_BIT(ARM_TRAJ_CART) | ARM_STATE_BIT(ARM_SPD_TEST) | \
                                 ARM_STATE_BIT(ARM_FORCE_TEST) | ARM_STATE_BIT(ARM_AUTO1) | \
                                 ARM_STATE_BIT(ARM_AUTO2) | ARM_STATE_BIT(ARM_AUTO3) | \
                                 ARM_STATE_BIT(ARM_PRE_ENABLE))

/* 目标状态是否属于本机角色的状态集 */
static bool Arm_StateAllowed(const Arm_t *arm, ArmState_t state)
{
    uint32_t mask = arm->config.state.role == ARM_ROLE_MASTER ? ARM_MASTER_STATE_MASK :
                                                                ARM_SERVANT_STATE_MASK;

    return (mask & ARM_STATE_BIT(state)) != 0U;
}

bool Arm_Init(Arm_t *arm, const ArmConfig_t *config)
{
    const uint8_t n = config->param.joint_count;

    memset(arm, 0, sizeof(*arm));
    /* 先校验再装配：失败时 arm 保持全 0，joint_count = 0，后续循环全部空转 */
    if (n < ARM_MIN_JOINTS || n > ARM_MAX_JOINTS)
    {
        return false;
    }
    if (!(config->param.traj.duration_s > 0.0f) || !(config->param.traj.cycle_s > 0.0f))
    {
        return false;   /* 也挡住 NaN */
    }
    for (uint8_t i = 0U; i < n; ++i)
    {
        const ArmJointLimit_t *limit = &config->param.limit[i];
        if (limit->angle_mode != ARM_ANGLE_MULTI_TURN && limit->angle_mode != ARM_ANGLE_PHYSICAL)
            return false;
        if (limit->angle_mode == ARM_ANGLE_PHYSICAL || limit->fixed_multi_limits)
        {
            if (!isfinite(limit->min_deg) || !isfinite(limit->max_deg) ||
                !(limit->min_deg < limit->max_deg) ||
                (limit->angle_mode == ARM_ANGLE_PHYSICAL &&
                 (limit->fixed_multi_limits || limit->max_deg - limit->min_deg >= 360.0f)) ||
                (config->param.use_differential && (i == ARM_J4 || i == ARM_J5)))
                return false;
            arm->angle_invalid_mask |= (uint8_t)(1U << i);
        }
        if (config->motor.joint[i] == NULL)
        {
            return false;
        }
    }
    arm->config = *config;
    /* 理论目标位姿：测试终点关节角按 DH 表正解，存下来供调试观察，触发时直接用。
     * 腰电机作为 7 轴 DH 的前置变换，这里按 q_waist=0 计算。 */
    Arm_ForwardKinematicsJoints(arm, config->param.traj.end_abs_deg, arm->traj_cart.end_pose);
    Arm_EndPoseToTcp(arm, (const float (*)[4])arm->traj_cart.end_pose, arm->traj_cart.end_tcp_pose);
    arm->ik_topology = IkAnalytic_Detect(config->param.dh, n);
    arm->state = config->state.init_state;
    /* 先按配置选逆解类型；选了解析但当前构型没有解析解，回落到数值 */
    arm->ik_type = (config->param.ik.type == ARM_IK_TYPE_ANALYTIC &&
                    IkAnalytic_IsAvailable(arm->ik_topology)) ? ARM_IK_TYPE_ANALYTIC
                                                              : ARM_IK_TYPE_NUMERIC;
    /* 无论初始状态是不是使能态，第一次进使能都要先对齐目标、清 PID */
    arm->host.ctrl_align_pending = 1U;
    arm->host.host_align_pending = config->state.init_state == ARM_HOST ? 1U : 0U;
    arm->test.align_pending = config->state.init_state == ARM_POS_TEST ? 1U : 0U;
    arm->spd_test.align_pending = config->state.init_state == ARM_SPD_TEST ? 1U : 0U;
    arm->ik_rc.align_pending = config->state.init_state == ARM_IK ? 1U : 0U;
    arm->traj.align_pending = config->state.init_state == ARM_TRAJ ? 1U : 0U;
    arm->traj_cart.align_pending = config->state.init_state == ARM_TRAJ_CART ? 1U : 0U;

    for (uint8_t i = 0U; i < n; ++i)
    {
        Motor_t *motor = config->motor.joint[i];
        const ArmJointGain_t *gain = &config->param.gain[i];

        /* 零点以模块参数为准，覆盖电机初始化时的默认值 */
        motor->zero_point = config->param.zero_point[i];
        /* 反馈帧绑到各自的 CAN 实例，回调只把数据解析进电机对象 */
        (void)Motor_BindCan(motor, config->periph.can[i]);
        /* 增益没填的关节保持全 0，输出恒为 0，即使能后不动 */
        PIDInitialize(&arm->joint_ctrl[i].pid, gain->kp, gain->ki, gain->kd,
                      gain->d_alpha, gain->sum_error_max, gain->output_max);
        /* 每个关节各有一个速度环，只在 ARM_SPD_TEST 里用；增益没填就恒为 0 输出 */
        const ArmJointGain_t *sgain = &config->param.speed_gain[i];

        PIDInitialize(&arm->joint_ctrl[i].spd_pid, sgain->kp, sgain->ki, sgain->kd,
                      sgain->d_alpha, sgain->sum_error_max, sgain->output_max);
        const ArmJointGain_t *brake = &config->param.speed_limit_gain[i];
        PIDInitialize(&arm->joint_ctrl[i].speed_limit_pid, brake->kp, brake->ki, brake->kd,
                      brake->d_alpha, brake->sum_error_max, brake->output_max);
    }
    if (config->motor.tcp_motor != NULL &&
        config->periph.can[ARM_J6] != NULL)
    {
        (void)Motor_BindCan(config->motor.tcp_motor,
                            config->periph.can[ARM_J6]);
    }
    /* 夹爪参数取 arm.h 里的默认宏，初始松开；必须在 memset 之后 */
    Arm_GripperInit(arm);
    arm->waist_ctrl.elapsed_ms = 10U;   /* 首周期立即发一帧零位置速度取反馈 */
    return true;
}

/*--------------------------------------状态机--------------------------------------*/
static bool Arm_StateChange(Arm_t *arm, ArmState_t state)
{
    const ArmState_t previous_state = arm->state;

    if (arm->config.param.joint_count == 0U || !Arm_StateAllowed(arm, state))
    {
        return false;
    }

    if (state != arm->state)
    {
        arm->state = state;
        /* 进使能态不能沿用上一个状态的目标和积分，下个周期先对齐观测 */
        arm->host.ctrl_align_pending = 1U;
        arm->host.host_align_pending = state == ARM_HOST ? 1U : 0U;
        arm->test.align_pending = state == ARM_POS_TEST ? 1U : 0U;
        arm->ik_rc.align_pending = state == ARM_IK ? 1U : 0U;
        arm->spd_test.align_pending = state == ARM_SPD_TEST ? 1U : 0U;
        arm->force_test.align_pending = state == ARM_FORCE_TEST ? 1U : 0U;
        arm->auto_core.align_pending = state == ARM_AUTO1 ? 1U : 0U;
        if (state == ARM_AUTO1 || state == ARM_PROTECTED)
        {
            arm->auto_core.ready = 0U;
            arm->auto_core.frame_valid = 0U;
            arm->auto_core.phi2_rad = 0.0f;
        }
        else if (previous_state == ARM_AUTO2 && arm->auto2.valid != 0U)
        {
            /* AUTO3 使用最终指令角，不是实测转角。 */
            arm->auto_core.phi2_rad = arm->auto2.phi_rad;
        }
        arm->auto2.align_pending = state == ARM_AUTO2 ? 1U : 0U;
        arm->auto2.valid = 0U;
        arm->auto2.phi_rad = 0.0f;
        arm->auto3.align_pending = state == ARM_AUTO3 ? 1U : 0U;
        arm->auto3.valid = 0U;
        arm->auto3.phi_rad = 0.0f;
        arm->auto_gripper_armed = 0U;   /* 进入后 CH4 要先回到释放区才能触发夹爪 */
        arm->force_test.limit_blocked = 0U;
        arm->force_test.ch4_gripper_armed = 0U;     /* 进入后 CH4 要先回到释放区才能触发夹爪 */
        /* 每次状态切换都清掉 TCP 目标力，不把上一个状态的力带进新状态 */
        Arm_ExtForceClear(arm);
        if (state == ARM_SPD_TEST)
        {
            /* 进入后默认被测关节 J0；CH4 要先回到释放区才能切换 */
            arm->spd_test.selected_joint = 0U;
            arm->spd_test.ch4_switch_armed = 0U;
            arm->spd_test.speed_mask = 0U;
            arm->spd_test.hold_mask = 0U;
        }
        if (state == ARM_POS_TEST)
        {
            arm->test.selected_joint = 0U;
            /* Do not change joint until CH4 is released after entering this state. */
            arm->test.ch4_switch_armed = 0U;
            arm->test.ch4_gripper_armed = 0U;
        }
        if (state == ARM_IK)
        {
            arm->ik_rc.attitude_mode = 0U;
            arm->ik_rc.ch4_switch_armed = 0U;
        }
        /* 每次状态切换都丢弃正在执行的轨迹；进入后 CH4 必须先回到释放区才能触发 */
        arm->traj.align_pending = state == ARM_TRAJ ? 1U : 0U;
        arm->traj_cart.align_pending = state == ARM_TRAJ_CART ? 1U : 0U;
        arm->traj_cart.ch4_switch_armed = 0U;
        arm->traj_cart.running = 0U;
        arm->traj_cart.done = 0U;
        arm->traj_cart.reject = 0U;
        arm->traj_cart.t_s = 0.0f;
        arm->traj.ch4_switch_armed = 0U;
        arm->traj.remote = arm->traj.remote_pending = false;
        arm->traj.running = 0U;
        arm->traj.done = 0U;
        arm->traj.reject_mask = 0U;
        arm->traj.t_s = 0.0f;

        /* HOST / IK 的每次进出都从零闭环、零有效目标开始，IK 活动状态一并退出 */
        arm->host.host_closed_loop_mask = 0U;
        arm->host.host_target_valid_mask = 0U;
        Arm_StopIk(arm);

        /* 从任何非保护状态切入保护时发一次失能；没有失能实现的电机跳过 */
        if (previous_state != ARM_PROTECTED && state == ARM_PROTECTED)
        {
            Arm_SendDisableCommand(arm);
        }
        else if (state == ARM_PRE_ENABLE)
        {
            /* 预使能只由 Arm_WaistControl 使能腰电机，其余关节保持失能 */
        }
        else if (state != ARM_PROTECTED &&
                 (previous_state == ARM_PROTECTED || previous_state == ARM_PRE_ENABLE))
        {
            /* Run once on the protection-exit / pre_enable->enable edge; never resend periodically. */
            Arm_SendEnableCommand(arm);
        }
    }
    return true;
}

bool Arm_SetState(Arm_t *arm, ArmState_t state)
{
    if (arm == NULL)
    {
        return false;
    }

    if (state != ARM_PROTECTED && (arm->angle_invalid_mask || arm->angle_rearm_required))
    {
        (void)Arm_StateChange(arm, ARM_PROTECTED);
        return false;
    }
    /* 遥控/状态机在 pre_enable 阶段会持续请求 pre_enable；已进入 enable 后不再回退到 pre_enable */
    if (state == ARM_PRE_ENABLE && arm->state == ARM_ENABLE)
    {
        return true;
    }
    /* 配置了腰电机时，任何非使能态请求 enable 都先进 pre_enable，等 Arm_Run 判定腰到位后自动进 enable */
    if (state == ARM_ENABLE && arm->config.motor.waist_motor != NULL && arm->state != ARM_ENABLE)
    {
        if (arm->state == ARM_PRE_ENABLE)
        {
            return true;
        }
        return Arm_StateChange(arm, ARM_PRE_ENABLE);
    }
    return Arm_StateChange(arm, state);
}

void Arm_SetRcOnline(Arm_t *arm, bool online)
{
    if (arm != NULL)
    {
        arm->host.rc_online = online ? 1U : 0U;
    }
}

void Arm_SetTestInput(Arm_t *arm, int16_t ch1, int16_t ch4)
{
    Arm_SetRcInput(arm, 0, ch1, 0, 0, ch4);
}

void Arm_SetRcInput(Arm_t *arm, int16_t ch0, int16_t ch1, int16_t ch2,
                    int16_t ch3, int16_t ch4)
{
    if (arm == NULL)
    {
        return;
    }

    arm->test.ch1 = ch1;
    arm->test.ch4 = ch4;
    arm->spd_test.ch1 = ch1;
    arm->spd_test.ch4 = ch4;
    arm->force_test.ch1 = ch1;
    arm->force_test.ch2 = ch2;
    arm->force_test.ch3 = ch3;
    arm->force_test.ch4 = ch4;
    arm->traj.ch4 = ch4;
    arm->traj_cart.ch4 = ch4;
    arm->ik_rc.ch0 = ch0;
    arm->ik_rc.ch1 = ch1;
    arm->ik_rc.ch2 = ch2;
    arm->ik_rc.ch3 = ch3;
    arm->ik_rc.ch4 = ch4;
}

ArmHostTargetResult_t Arm_SetHostTarget(Arm_t *arm, uint8_t joint, float target_deg,
                                        bool closed_loop, bool multi_turn)
{
    ArmJointCtrl_t *ctrl;
    uint8_t bit;
    bool was_closed_loop;

    if (arm == NULL || joint >= arm->config.param.joint_count)
    {
        return ARM_HOST_TARGET_BAD_TARGET;
    }
    if (arm->state != ARM_HOST)
    {
        return ARM_HOST_TARGET_WRONG_STATE;
    }

    if (!((target_deg - target_deg) == 0.0f))
    {
        return ARM_HOST_TARGET_BAD_TARGET;
    }

    /* A target may arrive before the first HOST control cycle. Latch this
     * entry's limits first, then apply the PC target instead of letting the
     * deferred alignment overwrite it on the next Arm_Run. */
    if (arm->host.host_align_pending != 0U)
    {
        Arm_AlignHostTarget(arm);
        arm->host.host_align_pending = 0U;
        arm->host.ctrl_align_pending = 0U;
    }

    ctrl = &arm->joint_ctrl[joint];
    if (multi_turn)
    {
        if (!(target_deg >= ctrl->limit_min_deg && target_deg <= ctrl->limit_max_deg))
        {
            return ARM_HOST_TARGET_BAD_TARGET;
        }
        ctrl->target_deg = target_deg;
    }
    else
    {
        const ArmJointLimit_t *limit = &arm->config.param.limit[joint];

        if (!(target_deg >= limit->min_deg && target_deg <= limit->max_deg))
        {
            return ARM_HOST_TARGET_BAD_TARGET;
        }
        const float delta_deg = target_deg - arm->observer.joint_abs_deg[joint];
        ctrl->target_deg = arm->observer.joint_deg[joint] + delta_deg;
        if (ctrl->target_deg < ctrl->limit_min_deg)
        {
            ctrl->target_deg = ctrl->limit_min_deg;
        }
        else if (ctrl->target_deg > ctrl->limit_max_deg)
        {
            ctrl->target_deg = ctrl->limit_max_deg;
        }
    }

    /* 显式的单关节目标接管：数值逆解会在下个周期覆盖它，所以先退出 */
    Arm_StopIk(arm);
    bit = (uint8_t)(1U << joint);
    was_closed_loop = (arm->host.host_closed_loop_mask & bit) != 0U;
    arm->host.host_target_deg[joint] = ctrl->target_deg;
    arm->host.host_target_valid_mask |= bit;
    if (closed_loop)
    {
        arm->host.host_closed_loop_mask |= bit;
    }
    else
    {
        arm->host.host_closed_loop_mask &= (uint8_t)~bit;
    }
    if (closed_loop != was_closed_loop)
    {
        PIDReset(&arm->joint_ctrl[joint].pid);
    }
    return ARM_HOST_TARGET_OK;
}

void Arm_StopHostControl(Arm_t *arm)
{
    if (arm == NULL)
    {
        return;
    }

    arm->host.host_closed_loop_mask = 0U;
    Arm_StopIk(arm);
    /* 只清上一周期已算好的前馈指令；Arm_Run 每周期都会重算，所以 HOST 下重力前馈会在下个周期恢复，
     * 要让它真正停掉靠切 ARM_PROTECTED（走零指令路径）或关闭 gravity.enable / 编译开关 */
    Arm_GravityClear(arm);
    Arm_FrictionClear(arm);
    Arm_ExtForceClear(arm);     /* 目标力一并清掉，退出 HOST 后不会带着旧的力指令 */
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        arm->joint_ctrl[i].output = 0.0f;
        PIDReset(&arm->joint_ctrl[i].pid);
    }
}

/*--------------------------------------重力补偿--------------------------------------*/
void Arm_GravityClear(Arm_t *arm)
{
    memset(arm->gravity.torque_cmd, 0, sizeof(arm->gravity.torque_cmd));
    arm->gravity.output_active = 0U;
}

void Arm_GravityUpdate(Arm_t *arm)
{
    ArmGravityState_t *gravity = &arm->gravity;

    if (arm->config.param.gravity.waist_beta != NULL)
    {
        float base[4][4];
        Arm_WaistTransform(arm, base);
        /* 腰角反馈缺失时不假设腰在零位，不输出错误前馈。 */
        gravity->model_valid = ArmDynamics_WaistGravity(&arm->config.param.gravity, arm->config.param.dh,
            arm->config.param.joint_count, arm->observer.joint_deg,
            arm->observer.waist_valid && !arm->angle_invalid_mask ? base[2] : NULL,
            arm->gripper.state == ARM_GRIPPER_HELD, gravity->torque_model);
    }
    else
    {
        gravity->model_valid = ArmDynamics_GravityModel(&arm->config.param.gravity, arm->config.param.dh,
                                                        arm->config.param.joint_count, arm->observer.joint_deg,
                                                        gravity->torque_model) ? 1U : 0U;
        /* 夹爪夹住物体（HELD）时叠加末端负载重力矩；抓取中 / 松开不补偿，保护态夹爪会回到松开所以自动停掉 */
        if (gravity->model_valid != 0U && arm->gripper.state == ARM_GRIPPER_HELD)
        {
            ArmDynamics_GravityPayloadAdd(arm->config.param.dh, arm->config.param.joint_count, arm->observer.joint_deg,
                                          arm->config.param.gravity.payload_mass_kg,
                                          arm->config.param.gravity.payload_com_m,
                                          arm->config.param.gravity.g, gravity->torque_model);
        }
    }
    gravity->output_active = 0U;
    /* 重力只做符号和有效性处理，不做单轴预限幅；PID 与重力相加后由控制层统一做总力矩限幅 */
    ArmDynamics_GravityCommand(gravity->torque_model, arm->config.param.joint_count, gravity->model_valid != 0U,
                               arm->config.param.gravity.sign, NULL,
                               arm->config.param.gravity.joint_mask, gravity->torque_cmd);
}

/*--------------------------------------TCP 目标力--------------------------------------*/
void Arm_ExtForceClear(Arm_t *arm)
{
    memset(&arm->ext_force, 0, sizeof(arm->ext_force));
}

bool Arm_SetTcpWrench(Arm_t *arm, const float wrench_tcp[TCP_FORCE_DIM])
{
    if (wrench_tcp == NULL)
    {
        Arm_ExtForceClear(arm);
        return true;
    }
    for (uint8_t i = 0U; i < TCP_FORCE_DIM; ++i)
    {
        if (!((wrench_tcp[i] - wrench_tcp[i]) == 0.0f))
        {
            return false;
        }
    }
    memcpy(arm->ext_force.wrench_tcp, wrench_tcp, sizeof(arm->ext_force.wrench_tcp));
    arm->ext_force.enable = 1U;
    return true;
}

void Arm_ExtForceUpdate(Arm_t *arm)
{
    ArmExtForceState_t *ext = &arm->ext_force;
    const uint8_t n = arm->config.param.joint_count;
    float tau[ARM_MAX_JOINTS];

    memset(ext->torque_joint, 0, sizeof(ext->torque_joint));
    memset(ext->torque_cmd, 0, sizeof(ext->torque_cmd));
    ext->output_active = 0U;
    ext->valid = 0U;
    if (ext->enable == 0U)
    {
        ext->status = (uint8_t)TCP_FORCE_OK;
        return;
    }
    ext->status = (uint8_t)ArmDynamics_ExtForceTorque(arm->config.param.dh, n,
                                                      (const float (*)[4])arm->config.param.end_to_tcp,
                                                      arm->observer.joint_deg, ext->wrench_tcp, tau);
    if (ext->status != (uint8_t)TCP_FORCE_OK)
    {
        return;     /* 失败时 torque_cmd 保持 0 */
    }
    /* 不乘符号：TCP 系三个轴的正方向就是力矩的正方向，关节空间力矩正方向 = 关节角增大方向 */
    memcpy(ext->torque_joint, tau, (size_t)n * sizeof(float));
    /* 差速腕：J4 电机同时承担 J4 和 J5 的力矩，J5 电机只承担 J5 的；未开差速时什么都不做 */
    TcpForce_DiffTorque(tau, n, arm->config.param.use_differential, ARM_J4, ARM_J5);
    memcpy(ext->torque_cmd, tau, (size_t)n * sizeof(float));
    ext->valid = 1U;
}

/*--------------------------------------摩擦补偿--------------------------------------*/
void Arm_FrictionClear(Arm_t *arm)
{
    memset(arm->friction.torque_cmd, 0, sizeof(arm->friction.torque_cmd));
    arm->friction.output_active = 0U;
}

void Arm_FrictionUpdate(Arm_t *arm)
{
    const ArmFrictionParam_t *param = &arm->config.param.friction;
    ArmFrictionState_t *friction = &arm->friction;

    Arm_FrictionClear(arm);
    if (param->enable == 0U)
    {
        return;
    }
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        if (((param->joint_mask >> i) & 1U) == 0U)
        {
            continue;
        }
        const float omega = arm->observer.motor_omega_dps[i];
        const float tau = param->coulomb_nm[i] * SignSmooth(omega, param->smooth_dps[i]) +
                          param->viscous_nm_per_dps[i] * omega;

        /* 非有限值（速度反馈异常）不输出 */
        friction->torque_cmd[i] = ((tau - tau) == 0.0f) ? tau : 0.0f;
    }
}

/*--------------------------------------夹爪--------------------------------------*/
void Arm_GripperInit(Arm_t *arm)
{
    /* 参数在 arm->config.param.gripper（module_init.c 配置），这里只清运行状态，初始松开 */
    memset(&arm->gripper, 0, sizeof(arm->gripper));
    arm->gripper.state = ARM_GRIPPER_RELEASED;
}

void Arm_GripperClear(Arm_t *arm)
{
    ArmGripper_t *gripper = &arm->gripper;

    gripper->state = ARM_GRIPPER_RELEASED;
    gripper->grasp_request = 0U;
    gripper->release_request = 0U;
    gripper->in_range = 0U;
    gripper->stall_cycles = 0U;
    gripper->lost_cycles = 0U;
    gripper->grasp_cycles = 0U;
    gripper->torque_cmd = 0.0f;
}

void Arm_GripperGrasp(Arm_t *arm)
{
    if (arm != NULL)
    {
        arm->gripper.grasp_request = 1U;
    }
}

void Arm_GripperRelease(Arm_t *arm)
{
    if (arm != NULL)
    {
        arm->gripper.release_request = 1U;
    }
}

void Arm_GripperUpdate(Arm_t *arm)
{
    ArmGripper_t *gripper = &arm->gripper;
    const ArmGripperParam_t *param = &arm->config.param.gripper;
    const Motor_t *motor = arm->config.motor.tcp_motor;

    /* 保护态 / 无夹爪电机 / 周期未配置 / 电机无反馈：回松开、零力矩，不残留请求和计数 */
    if (motor == NULL || !(param->cycle_s > 0.0f) || arm->state == ARM_PROTECTED || motor->feedback.status == MOTOR_NO_FEEDBACK ||
        motor->feedback.status == MOTOR_COMM_LOST)
    {
        Arm_GripperClear(arm);
        return;
    }

    gripper->angle_deg = motor->feedback.multi_angle_deg;
    gripper->omega_dps = motor->feedback.omega_rads * MOTOR_RAD_TO_DEG;
    /* 非有限值（反馈异常）按松开处理 */
    if (((gripper->angle_deg - gripper->angle_deg) != 0.0f) ||
        ((gripper->omega_dps - gripper->omega_dps) != 0.0f))
    {
        Arm_GripperClear(arm);
        return;
    }

    const bool in_range = gripper->angle_deg >= param->range_min_deg &&
                          gripper->angle_deg <= param->range_max_deg;
    const bool slow = fabsf(gripper->omega_dps) < param->stall_speed_dps;
    const uint32_t need_cycles = (uint32_t)(param->stall_time_s / param->cycle_s);
    const uint32_t timeout_cycles = (uint32_t)(param->grasp_timeout_s / param->cycle_s);

    gripper->in_range = in_range ? 1U : 0U;

    /* 松开请求优先于抓取请求 */
    if (gripper->release_request != 0U)
    {
        gripper->state = ARM_GRIPPER_RELEASED;
    }
    else if (gripper->grasp_request != 0U && gripper->state == ARM_GRIPPER_RELEASED)
    {
        gripper->state = ARM_GRIPPER_GRASPING;
        gripper->stall_cycles = 0U;
        gripper->lost_cycles = 0U;
        gripper->grasp_cycles = 0U;
    }
    gripper->grasp_request = 0U;
    gripper->release_request = 0U;

    switch (gripper->state)
    {
    case ARM_GRIPPER_GRASPING:
        gripper->grasp_cycles++;
        gripper->torque_cmd = param->grasp_torque_nm;
        gripper->stall_cycles = (in_range && slow) ? gripper->stall_cycles + 1U : 0U;
        /* 区间外堵转：夹到端点或卡死，不是合适的抓取 */
        gripper->lost_cycles = (!in_range && slow) ? gripper->lost_cycles + 1U : 0U;
        if (gripper->stall_cycles >= need_cycles)
        {
            gripper->state = ARM_GRIPPER_HELD;
            gripper->lost_cycles = 0U;
            gripper->torque_cmd = param->hold_torque_nm;
        }
        else if (gripper->lost_cycles >= need_cycles || gripper->grasp_cycles >= timeout_cycles)
        {
            gripper->state = ARM_GRIPPER_RELEASED;
            gripper->torque_cmd = -param->release_torque_nm;
        }
        break;

    case ARM_GRIPPER_HELD:
        gripper->torque_cmd = param->hold_torque_nm;
        /* 保持中堵转条件持续丢失（物体滑脱、夹爪被推开）：回松开 */
        gripper->lost_cycles = (in_range && slow) ? 0U : gripper->lost_cycles + 1U;
        if (gripper->lost_cycles >= need_cycles)
        {
            gripper->state = ARM_GRIPPER_RELEASED;
            gripper->torque_cmd = -param->release_torque_nm;
        }
        break;

    case ARM_GRIPPER_RELEASED:
    default:
        gripper->state = ARM_GRIPPER_RELEASED;
        gripper->torque_cmd = -param->release_torque_nm;
        break;
    }
}

static void Arm_UpdateWaist(Arm_t *arm)
{
    Motor_t *waist = arm->config.motor.waist_motor;
    if (waist != NULL)
    {
        Motor_UpdateFeedbackStatus(waist);
        if (waist->feedback_angle_valid && isfinite(waist->feedback.multi_angle_deg))
        {
            arm->observer.waist_deg = Motor_Direction(waist) * waist->feedback.multi_angle_deg;
            arm->observer.waist_valid = 1U;
        }
        else
        {
            arm->observer.waist_valid = 0U;
        }
    }
    else
    {
        arm->observer.waist_deg = 0.0f;
        arm->observer.waist_valid = 0U;
    }
}

static bool Arm_WaistAtTarget(const Arm_t *arm)
{
    const Motor_t *waist = arm->config.motor.waist_motor;
    if (waist == NULL || !waist->feedback_angle_valid ||
        !isfinite(waist->feedback.multi_angle_deg) ||
        (waist->feedback.status != MOTOR_ENABLED && waist->feedback.status != MOTOR_DISABLED))
    {
        return false;
    }
    const float angle_deg = Motor_Direction(waist) * waist->feedback.multi_angle_deg;
    return fabsf(angle_deg - arm->config.param.waist.target_deg) < ARM_WAIST_ARRIVE_DEG;
}

void Arm_Run(Arm_t *arm)
{
    /*--------------------------------------观测--------------------------------------*/
    Arm_UpdateJointAngle(arm);
    if (arm->angle_invalid_mask != 0U)
    {
        if (arm->state != ARM_PROTECTED) arm->angle_rearm_required = true;
        (void)Arm_StateChange(arm, ARM_PROTECTED);
    }
    else if (arm->protection_requested && arm->host.rc_online)
    {
        arm->angle_rearm_required = false;
    }
    Arm_UpdateWaist(arm);
    Arm_ForwardKinematics(arm);
    Arm_ExtractPose(arm);
    /* 重力矩依赖本周期刚更新的关节角，所以放在观测之后、控制之前；只计算，是否输出由 ARM_GRAVITY_OUTPUT 决定 */
    Arm_GravityUpdate(arm);
    /* 摩擦力矩依赖本周期的电机角速度，同样只计算，是否输出由 ARM_FRICTION_OUTPUT 决定 */
    Arm_FrictionUpdate(arm);
    /* 力矩测试状态先由遥控通道写好 TCP 目标力，下面的 Arm_ExtForceUpdate 才能当周期映射 */
    Arm_ForceTestUpdate(arm);
    Arm_AutoGripperUpdate(arm);
    /* TCP 目标力依赖本周期的关节角，只计算，是否输出由 ARM_EXTFORCE_OUTPUT 决定 */
    Arm_ExtForceUpdate(arm);
    /* 夹爪状态机依赖本周期的夹爪电机反馈，只算力矩指令，由发送层写进 tcp_motor */
    if (arm->traj.remote) Arm_GripperClear(arm);
    else Arm_GripperUpdate(arm);

    /*--------------------------------------控制与通信--------------------------------------*/
    Arm_UpdateTarget(arm);
    Arm_JointControl(arm);
    Arm_WaistControl(arm);
    /* pre_enable -> enable：腰电机角度误差小于门限后自动进入使能 */
    if (arm->state == ARM_PRE_ENABLE && Arm_WaistAtTarget(arm))
    {
        (void)Arm_StateChange(arm, ARM_ENABLE);
    }
}
