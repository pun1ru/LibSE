#include "arm_jointctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "algorism.h"
#include "arm_auto.h"
#include "arm_ik.h"
#include "arm_kinematics.h"
#include "position_tran.h"

_Static_assert(ARM_TEST_CH4_RELEASE_THRESHOLD < ARM_TEST_CH4_SWITCH_THRESHOLD,
               "ARM_POS_TEST CH4 release threshold must be below its switch threshold");

static void Arm_UpdateMultiTurnLimit(const Arm_t *arm, uint8_t joint,
                                     ArmJointCtrl_t *ctrl)
{
    const ArmJointLimit_t *limit = &arm->config.param.limit[joint];
    if (limit->angle_mode == ARM_ANGLE_PHYSICAL || limit->fixed_multi_limits)
    {
        ctrl->limit_min_deg = limit->min_deg;
        ctrl->limit_max_deg = limit->max_deg;
        return;
    }
    const float current_abs_deg = arm->observer.joint_abs_deg[joint];
    const float current_multi_deg = arm->observer.joint_deg[joint];

    ctrl->limit_min_deg = current_multi_deg + (limit->min_deg - current_abs_deg);
    ctrl->limit_max_deg = current_multi_deg + (limit->max_deg - current_abs_deg);
}

/*--------------------------------------控制--------------------------------------*/
/* 与位置环并联，只对超出阈值的速度分量制动。反馈和力矩均按电机方向折算。 */
static float Arm_SpeedBrake(Arm_t *arm, uint8_t joint)
{
    PIDStruct *pid = &arm->joint_ctrl[joint].speed_limit_pid;
    const float vmax = arm->config.param.limit[joint].max_vel_dps;
    const float omega = arm->observer.motor_omega_dps[joint];
    if (!(vmax > 0.0f) || !(pid->output_max > 0.0f) || !isfinite(omega) || fabsf(omega) <= vmax)
    {
        PIDReset(pid);
        return 0.0f;
    }

    const float error = (omega > 0.0f ? vmax : -vmax) - omega;
    if (pid->cur_error * error < 0.0f)
    {
        PIDReset(pid); /* 相邻采样直接跨过整个速度区间时不继承反向积分 */
    }
    const float brake = PIDUpdate(pid, error);
    /* 回落阶段的微分项可能反号，禁止制动环助推。 */
    if (!isfinite(brake) || brake * omega > 0.0f)
    {
        PIDReset(pid);
        return 0.0f;
    }
    return brake;
}

/* 纯力矩通道：速度环、前馈和超速制动合并限幅，不包含位置 PID。 */
static float Arm_LimitPureTorque(Arm_t *arm, uint8_t joint, float torque)
{
    torque += Arm_SpeedBrake(arm, joint);
    const float limit = arm->config.param.native_mit ? arm->config.param.mit_gain[joint].torque_max
                                                     : arm->config.param.gain[joint].torque_max;

    if (!(limit > 0.0f) || !isfinite(limit) || !isfinite(torque))
    {
        return 0.0f;
    }
    return torque > limit ? limit : (torque < -limit ? -limit : torque);
}

#if ARM_GRAVITY_OUTPUT
/* 闭环关节的最终输出 = PID 输出 + 重力前馈（sign 已在 Arm_GravityUpdate 里乘过，这里不再乘）
 * 重力前馈不受 PID 的 output_max 限制；与其他前馈共享纯力矩限幅 */
static float Arm_AddGravity(Arm_t *arm, uint8_t joint, float pid_output)
{
    if (arm->config.param.gravity.enable == 0U || arm->gravity.model_valid == 0U)
    {
        return pid_output;
    }
    arm->gravity.output_active = 1U;
    return pid_output + arm->gravity.torque_cmd[joint];
}
#endif

#if ARM_FRICTION_OUTPUT
/* 闭环关节的最终输出再叠加摩擦前馈（已按 joint_mask 屏蔽，符号由 omega 决定，这里不再乘）
 * 与重力一样不单独限幅，叠加后由调用方做纯力矩限幅 */
static float Arm_AddFriction(Arm_t *arm, uint8_t joint, float output)
{
    if (arm->config.param.friction.enable == 0U)
    {
        return output;
    }
    arm->friction.output_active = 1U;
    return output + arm->friction.torque_cmd[joint];
}
#endif

#if ARM_EXTFORCE_OUTPUT
/* 闭环关节的最终输出再叠加 TCP 目标力映射出的电机力矩（差速腕已在 Arm_ExtForceUpdate 里换算，不乘符号）
 * 与重力、摩擦一样不单独限幅，叠加后由调用方做纯力矩限幅 */
static float Arm_AddExtForce(Arm_t *arm, uint8_t joint, float output)
{
    if (arm->ext_force.enable == 0U || arm->ext_force.valid == 0U)
    {
        return output;
    }
    arm->ext_force.output_active = 1U;
    return output + arm->ext_force.torque_cmd[joint];
}
#endif

/* AUTO1/2/3：CH4 超过 SWITCH 边沿触发夹爪切换（松开 -> 抓取，抓取中 / 抓取成功 -> 松开），回到 RELEASE 以内才重新允许 */
void Arm_AutoGripperUpdate(Arm_t *arm)
{
    const int16_t ch4 = arm->ik_rc.ch4;

    if (arm->state != ARM_AUTO1 && arm->state != ARM_AUTO2 && arm->state != ARM_AUTO3)
    {
        return;
    }
    if (ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (arm->auto_gripper_armed != 0U)
        {
            if (arm->gripper.state == ARM_GRIPPER_RELEASED)
            {
                Arm_GripperGrasp(arm);
            }
            else
            {
                Arm_GripperRelease(arm);
            }
            arm->auto_gripper_armed = 0U;
        }
    }
    else if (ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        arm->auto_gripper_armed = 1U;
    }
}

void Arm_ForceTestUpdate(Arm_t *arm)
{
    ArmForceTest_t *ft = &arm->force_test;
    const ArmExtForceState_t *ext = &arm->ext_force;
    /* 幅值优先级：在线改的 ft->torque_nm > module_init 配置 > arm.h 默认宏 */
    const float cfg_mag = arm->config.param.force_test_torque_nm > 0.0f ? arm->config.param.force_test_torque_nm
                                                                         : ARM_FORCE_TEST_TORQUE_NM;
    const float mag = ft->torque_nm > 0.0f ? ft->torque_nm : cfg_mag;
    const int16_t ch[3] = {ft->ch1, ft->ch2, ft->ch3};
    float wrench[TCP_FORCE_DIM] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    bool any = false;

    if (arm->state != ARM_FORCE_TEST)
    {
        return;
    }
    if (ft->align_pending != 0U)
    {
        Arm_ExtForceClear(arm);     /* 限位还没锁存，先不出力 */
        return;
    }
    /* CH4 边沿触发夹爪，和 ARM_POS_TEST 一致：超过 SWITCH 触发一次，回到 RELEASE 以内才重新允许。
     * 触发是切换：松开 -> 抓取，抓取中 / 抓取成功 -> 松开 */
    if (ft->ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (ft->ch4_gripper_armed != 0U)
        {
            if (arm->gripper.state == ARM_GRIPPER_RELEASED)
            {
                Arm_GripperGrasp(arm);
            }
            else
            {
                Arm_GripperRelease(arm);
            }
            ft->ch4_gripper_armed = 0U;
        }
    }
    else if (ft->ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        ft->ch4_gripper_armed = 1U;
    }

    /* CH1 -> Mx，CH2 -> My，CH3 -> Mz，正方向就是 TCP 系各轴正方向 */
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        if (ch[i] > ARM_FORCE_TEST_CH_THRESHOLD)
        {
            wrench[3U + i] = mag;
            any = true;
        }
        else if (ch[i] < -ARM_FORCE_TEST_CH_THRESHOLD)
        {
            wrench[3U + i] = -mag;
            any = true;
        }
    }
    if (!any)
    {
        ft->limit_blocked = 0U;     /* 摇杆全部回中才解锁 */
    }
    else if (ft->limit_blocked == 0U && ext->valid != 0U)
    {
        /* 上一周期映射出的关节力矩若把某个关节往限位推，且已进入限位余量内，就锁住 */
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            const ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];
            const float q = arm->observer.joint_deg[i];

            if ((ext->torque_joint[i] > 0.0f && q >= ctrl->limit_max_deg - ARM_FORCE_TEST_LIMIT_MARGIN_DEG) ||
                (ext->torque_joint[i] < 0.0f && q <= ctrl->limit_min_deg + ARM_FORCE_TEST_LIMIT_MARGIN_DEG))
            {
                ft->limit_blocked = 1U;
                break;
            }
        }
    }
    if (ft->limit_blocked != 0U)
    {
        memset(wrench, 0, sizeof(wrench));
    }
    (void)Arm_SetTcpWrench(arm, wrench);
}

/* 进使能态的第一次控制前调用：锁存当前圈的多圈限位，再把目标对齐当前多圈关节角，PID 清零
 * 本次使能期间一直使用这组限位，跨圈后也不会重新映射到另一圈
 * 即使越过软件限位，初始指令也从实测角起步，后续目标仍受限位和限速约束 */
void Arm_AlignJointTarget(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

        Arm_UpdateMultiTurnLimit(arm, i, ctrl);
        ctrl->target_deg = arm->observer.joint_deg[i];
        ctrl->target_cmd_deg = ctrl->target_deg;
        ctrl->output = 0.0f;
        PIDReset(&ctrl->pid);
        PIDReset(&ctrl->spd_pid);
    }
}

void Arm_AlignHostTarget(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

        Arm_UpdateMultiTurnLimit(arm, i, ctrl);
        ctrl->target_deg = arm->observer.joint_deg[i];
        ctrl->target_cmd_deg = ctrl->target_deg;
        ctrl->output = 0.0f;
        PIDReset(&ctrl->pid);
        arm->host.host_target_deg[i] = ctrl->target_deg;
    }
    arm->host.host_closed_loop_mask = 0U;
    arm->host.host_target_valid_mask = 0U;
}

void Arm_TrackJointTarget(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        arm->joint_ctrl[i].target_deg = arm->observer.joint_deg[i];
        arm->joint_ctrl[i].target_cmd_deg = arm->observer.joint_deg[i];
    }
}

static void Arm_UpdateTestTarget(Arm_t *arm)
{
    ArmTest_t *test = &arm->test;
    const int16_t ch1 = test->ch1;

    if (test->selected_joint >= arm->config.param.joint_count)
    {
        test->selected_joint = 0U;
    }

    /* CH4 is an edge selector. It cycles once per throw and must return to
     * the release band before another joint can be selected. */
    if (test->ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (test->ch4_switch_armed != 0U)
        {
            test->selected_joint = (uint8_t)((test->selected_joint + 1U) % arm->config.param.joint_count);
            test->ch4_switch_armed = 0U;
        }
    }
    else if (test->ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        test->ch4_switch_armed = 1U;
    }

    /* CH4 反向边沿触发夹爪，和切关节的正向 CH4 相反：低于 -SWITCH 触发一次，回到 -RELEASE 以上才重新允许。
     * 触发是切换：松开 -> 抓取，抓取中 / 抓取成功 -> 松开 */
    if (test->ch4 < -ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (test->ch4_gripper_armed != 0U)
        {
            if (arm->gripper.state == ARM_GRIPPER_RELEASED)
            {
                Arm_GripperGrasp(arm);
            }
            else
            {
                Arm_GripperRelease(arm);
            }
            test->ch4_gripper_armed = 0U;
        }
    }
    else if (test->ch4 > -ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        test->ch4_gripper_armed = 1U;
    }

    if (ch1 > ARM_TEST_CH1_DEADBAND)
    {
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[test->selected_joint];

        ctrl->target_deg += ((float)(ch1 - ARM_TEST_CH1_DEADBAND) /
                             (660.0f - (float)ARM_TEST_CH1_DEADBAND)) *
                            ARM_TEST_TARGET_MAX_STEP_DEG;
    }
    else if (ch1 < -ARM_TEST_CH1_DEADBAND)
    {
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[test->selected_joint];

        ctrl->target_deg += ((float)(ch1 + ARM_TEST_CH1_DEADBAND) /
                             (660.0f - (float)ARM_TEST_CH1_DEADBAND)) *
                            ARM_TEST_TARGET_MAX_STEP_DEG;
    }

    {
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[test->selected_joint];

        ctrl->target_deg = DoubleEdgeLimiter(ctrl->target_deg,
                                             ctrl->limit_min_deg,
                                             ctrl->limit_max_deg);
    }
}

/* ARM_SPD_TEST 首次进入：锁存限位、对齐观测，并把所有关节锁在当前电机角上走角度环，被测关节 J0 除外 */
static void Arm_AlignSpdTest(Arm_t *arm)
{
    ArmSpdTest_t *st = &arm->spd_test;

    Arm_AlignJointTarget(arm);
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        st->motor_hold_deg[i] = arm->observer.motor_deg[i];
        arm->joint_ctrl[i].speed_target_dps = 0.0f;
    }
    st->speed_mask = 0U;
    st->hold_mask = (uint8_t)(Arm_AllJointsMask(arm) & (uint8_t)~(1U << st->selected_joint));
}

/* ARM_SPD_TEST 每周期的目标更新：
 *   CH4 边沿：被测关节循环切换，旧关节在当前电机角上改回角度环保持；
 *   CH1 超过阈值：被测关节走速度环，目标 = ±speed_target_dps；
 *   CH1 在阈值内：被测关节不走任何环，只剩重力前馈；
 *   朝限位推杆且距限位不足 MARGIN：改为在当前电机角上角度环保持，反向推杆可恢复速度环。 */
static void Arm_UpdateSpdTestTarget(Arm_t *arm)
{
    ArmSpdTest_t *st = &arm->spd_test;
    const uint8_t n = arm->config.param.joint_count;
    int8_t dir = 0;
    bool blocked = false;

    if (st->selected_joint >= n)
    {
        st->selected_joint = 0U;
    }

    if (st->ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (st->ch4_switch_armed != 0U)
        {
            const uint8_t old = st->selected_joint;
            ArmJointCtrl_t *old_ctrl = &arm->joint_ctrl[old];

            /* 旧关节退出速度测试：在当前电机角上改回角度环 */
            st->motor_hold_deg[old] = arm->observer.motor_deg[old];
            old_ctrl->target_deg = arm->observer.joint_deg[old];
            old_ctrl->speed_target_dps = 0.0f;
            PIDReset(&old_ctrl->pid);
            PIDReset(&old_ctrl->spd_pid);
            st->hold_mask |= (uint8_t)(1U << old);
            st->speed_mask = 0U;
            st->selected_joint = (uint8_t)((old + 1U) % n);
            st->ch4_switch_armed = 0U;
        }
    }
    else if (st->ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        st->ch4_switch_armed = 1U;
    }

    {
        const uint8_t joint = st->selected_joint;
        const uint8_t bit = (uint8_t)(1U << joint);
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[joint];
        const float joint_deg = arm->observer.joint_deg[joint];

        if (st->ch1 > ARM_SPD_TEST_CH1_THRESHOLD)
        {
            dir = 1;
        }
        else if (st->ch1 < -ARM_SPD_TEST_CH1_THRESHOLD)
        {
            dir = -1;
        }
        if ((dir > 0 && joint_deg >= ctrl->limit_max_deg - ARM_SPD_TEST_LIMIT_MARGIN_DEG) ||
            (dir < 0 && joint_deg <= ctrl->limit_min_deg + ARM_SPD_TEST_LIMIT_MARGIN_DEG))
        {
            blocked = true;
        }

        st->speed_mask = 0U;
        ctrl->speed_target_dps = 0.0f;
        if (dir != 0 && !blocked)
        {
            st->hold_mask &= (uint8_t)~bit;
            st->speed_mask = bit;
            const float vmax = arm->config.param.limit[joint].max_vel_dps;
            const float requested = fabsf(arm->config.param.speed_target_dps[joint]);
            const float speed = (vmax > 0.0f && requested > vmax) ? vmax : requested;
            ctrl->speed_target_dps = dir > 0 ? speed : -speed;
        }
        else if (blocked)
        {
            if ((st->hold_mask & bit) == 0U)
            {
                /* 刚碰到限位边缘：锁存当前电机角并清角度环积分 */
                st->motor_hold_deg[joint] = arm->observer.motor_deg[joint];
                PIDReset(&ctrl->pid);
                st->hold_mask |= bit;
            }
        }
        else
        {
            st->hold_mask &= (uint8_t)~bit;
        }
        if ((st->hold_mask & bit) == 0U)
        {
            /* 速度环或自由状态下，关节目标只用于显示，跟随观测 */
            ctrl->target_deg = joint_deg;
        }
    }
}

/* 以当前观测角为起点、测试终点为终点规划；任一关节终点超出限位则整体拒绝，不动 */
static void Arm_StartTraj(Arm_t *arm)
{
    ArmTraj_t *tr = &arm->traj;
    const uint8_t n = arm->config.param.joint_count;
    float q0[ARM_MAX_JOINTS];
    float qf[ARM_MAX_JOINTS];
    float zero[ARM_MAX_JOINTS] = {0.0f};
    float duration = arm->config.param.traj.duration_s;
    uint8_t reject = 0U;

    for (uint8_t i = 0U; i < n; ++i)
    {
        const ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

        q0[i] = arm->observer.joint_deg[i];
        const float end_abs = tr->remote ? tr->remote_abs_deg[i] : arm->config.param.traj.end_abs_deg[i];
        qf[i] = q0[i] + (end_abs - arm->observer.joint_abs_deg[i]);
        if (!(qf[i] >= ctrl->limit_min_deg && qf[i] <= ctrl->limit_max_deg))
        {
            reject |= (uint8_t)(1U << i);   /* 也挡住 NaN */
        }
        else
        {
            /* 三次曲线端点速度 0，峰值 = 1.5 * |位移| / T；T 取各关节所需的最大值，保证同时到达且不超速 */
            const float vmax = arm->config.param.limit[i].max_vel_dps;
            const float h = qf[i] - q0[i];
            const float t_need = (vmax > 0.0f) ? 1.5f * (h < 0.0f ? -h : h) / vmax : 0.0f;

            if (t_need > duration)
            {
                duration = t_need;
            }
        }
    }

    if (reject == 0U && !TrajJoint_Init(&tr->traj, n, q0, qf, zero, zero, duration))
    {
        reject = 0xFFU;
    }
    tr->reject_mask = reject;
    if (reject != 0U)
    {
        return;
    }
    tr->t_s = 0.0f;
    tr->done = 0U;
    tr->running = 1U;
}

/* CH4 回差边沿触发一次；运行中的触发被忽略。非运行时目标保持不变（对齐值或上一条轨迹的终点） */
static void Arm_UpdateTrajTarget(Arm_t *arm)
{
    ArmTraj_t *tr = &arm->traj;

    if (tr->remote) {
        if (tr->remote_pending) {
            tr->remote_pending = false;
            tr->running = 0U;
            Arm_StartTraj(arm);
            if (tr->reject_mask) (void)Arm_SetState(arm, ARM_PROTECTED);
        }
    } else if (tr->ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (tr->ch4_switch_armed != 0U)
        {
            tr->ch4_switch_armed = 0U;
            if (tr->running == 0U)
            {
                Arm_StartTraj(arm);
            }
        }
    }
    else if (tr->ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        tr->ch4_switch_armed = 1U;
    }

    if (tr->running != 0U)
    {
        float q[ARM_MAX_JOINTS];

        tr->t_s += arm->config.param.traj.cycle_s;
        TrajJoint_Eval(&tr->traj, tr->t_s, q, NULL, NULL);
        for (uint8_t i = 0U; i < tr->traj.n; ++i)
        {
            arm->joint_ctrl[i].target_deg = q[i];
        }
        if (tr->t_s >= tr->traj.duration_s)
        {
            tr->running = 0U;
            tr->done = 1U;
        }
    }
}

/* ARM_TRAJ_CART（左下 + 右中）：进入时以当前 DH 末端位姿建立 IK 目标，之后每个周期把轨迹位姿交给数值 IK。
 * 终点 = traj_cart.end_pose（traj.end_abs_deg 这组关节角的 DH 正解位姿，Arm_Init 时算好）；起点 = 触发时的当前指令位姿（第一次即进入时的位姿）。
 * 位置直线 + 姿态 slerp，时间律三次（端点速度 0），总耗时和周期与 ARM_TRAJ 共用 */
static void Arm_InitTrajCart(Arm_t *arm)
{
    ArmTrajCart_t *tc = &arm->traj_cart;

    Arm_AlignJointTarget(arm);
    memcpy(tc->pose, arm->observer.end_to_base, sizeof(tc->pose));
    if (Arm_SetNumericIkTarget(arm, (const float (*)[4])tc->pose, NULL) == ARM_IK_OK)
    {
        tc->align_pending = 0U;
        arm->host.ctrl_align_pending = 0U;
    }
}

static void Arm_StartTrajCart(Arm_t *arm)
{
    ArmTrajCart_t *tc = &arm->traj_cart;

    if (!TrajCart_Init(&tc->traj, (const float (*)[4])tc->pose, (const float (*)[4])tc->end_pose,
                       arm->config.param.traj.duration_s, TRAJ_TIME_CUBIC))
    {
        tc->reject = 1U;
        return;
    }
    tc->reject = 0U;
    tc->t_s = 0.0f;
    tc->done = 0U;
    tc->running = 1U;
}

static void Arm_UpdateTrajCartTarget(Arm_t *arm)
{
    ArmTrajCart_t *tc = &arm->traj_cart;

    if (tc->ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (tc->ch4_switch_armed != 0U)
        {
            tc->ch4_switch_armed = 0U;
            if (tc->running == 0U)
            {
                Arm_StartTrajCart(arm);
            }
        }
    }
    else if (tc->ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        tc->ch4_switch_armed = 1U;
    }

    if (tc->running != 0U)
    {
        tc->t_s += arm->config.param.traj.cycle_s;
        TrajCart_Eval(&tc->traj, tc->t_s, NULL, NULL, tc->pose);
        if (tc->t_s >= tc->traj.duration_s)
        {
            tc->running = 0U;
            tc->done = 1U;
        }
    }
    /* 不在运行时 pose 保持不变，IK 继续把关节目标收敛到它 */
    memcpy(arm->ik.target, tc->pose, sizeof(arm->ik.target));
    Arm_StepIk(arm);
}

float Arm_RcAxis(int16_t channel)
{
    int16_t value = channel;
    const float span = 660.0f - (float)ARM_TEST_CH1_DEADBAND;

    if (value > 660)
    {
        value = 660;
    }
    else if (value < -660)
    {
        value = -660;
    }
    if (value > ARM_TEST_CH1_DEADBAND)
    {
        return ((float)(value - ARM_TEST_CH1_DEADBAND)) / span;
    }
    if (value < -ARM_TEST_CH1_DEADBAND)
    {
        return ((float)(value + ARM_TEST_CH1_DEADBAND)) / span;
    }
    return 0.0f;
}

static void Arm_BuildRcIkPose(const Arm_t *arm, float target[4][4])
{
    const ArmIkRc_t *rc = &arm->ik_rc;
    float euler[3];
    float rotation[3][3];

    euler[EULER_ROLL] = rc->target_euler_deg[0] * MOTOR_DEG_TO_RAD;
    euler[EULER_PITCH] = rc->target_euler_deg[1] * MOTOR_DEG_TO_RAD;
    euler[EULER_YAW] = rc->target_euler_deg[2] * MOTOR_DEG_TO_RAD;
    Euler_ToMatrix(euler, rotation);

    memset(target, 0, sizeof(float) * 16U);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        for (unsigned int j = 0U; j < 3U; ++j)
        {
            target[i][j] = rotation[i][j];
        }
    }
    target[3][3] = 1.0f;
    target[0][3] = rc->target_position_m[0];
    target[1][3] = rc->target_position_m[1];
    target[2][3] = rc->target_position_m[2];
}

static void Arm_UpdateRcIkTarget(Arm_t *arm)
{
    ArmIkRc_t *rc = &arm->ik_rc;
    float tcp_target[4][4];
    float end_target[4][4];

    if (rc->ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
    {
        if (rc->ch4_switch_armed != 0U)
        {
            rc->attitude_mode = rc->attitude_mode == 0U ? 1U : 0U;
            rc->ch4_switch_armed = 0U;
        }
    }
    else if (rc->ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD)
    {
        rc->ch4_switch_armed = 1U;
    }

    if (rc->attitude_mode == 0U)
    {
        rc->target_position_m[0] += Arm_RcAxis(rc->ch1) * ARM_IK_RC_POS_STEP_M;
        rc->target_position_m[1] += Arm_RcAxis(rc->ch2) * ARM_IK_RC_POS_STEP_M;
        rc->target_position_m[2] += Arm_RcAxis(rc->ch3) * ARM_IK_RC_POS_STEP_M;
    }
    else
    {
        rc->target_euler_deg[0] =
            Angle_WrapDeg180(rc->target_euler_deg[0] +
                           Arm_RcAxis(rc->ch0) * ARM_IK_RC_ROT_STEP_DEG);
        rc->target_euler_deg[1] += Arm_RcAxis(rc->ch3) * ARM_IK_RC_ROT_STEP_DEG;
        if (rc->target_euler_deg[1] > ARM_IK_RC_PITCH_LIMIT_DEG)
        {
            rc->target_euler_deg[1] = ARM_IK_RC_PITCH_LIMIT_DEG;
        }
        else if (rc->target_euler_deg[1] < -ARM_IK_RC_PITCH_LIMIT_DEG)
        {
            rc->target_euler_deg[1] = -ARM_IK_RC_PITCH_LIMIT_DEG;
        }
        rc->target_euler_deg[2] =
            Angle_WrapDeg180(rc->target_euler_deg[2] +
                           Arm_RcAxis(rc->ch2) * ARM_IK_RC_ROT_STEP_DEG);
    }

    Arm_BuildRcIkPose(arm, tcp_target);
    Arm_TcpTargetToEnd(arm, tcp_target, end_target);
    memcpy(arm->ik.target, end_target, sizeof(end_target));
    Arm_StepIk(arm);
}

static void Arm_InitRcIkTarget(Arm_t *arm)
{
    float tcp_target[4][4];
    float end_target[4][4];

    Arm_AlignJointTarget(arm);
    arm->host.ctrl_align_pending = 0U;
    memcpy(arm->ik_rc.target_position_m, arm->observer.tcp_position_m,
           sizeof(arm->ik_rc.target_position_m));
    memcpy(arm->ik_rc.target_euler_deg, arm->observer.tcp_euler_deg,
           sizeof(arm->ik_rc.target_euler_deg));
    memcpy(tcp_target, arm->observer.tcp_to_base, sizeof(tcp_target));
    Arm_TcpTargetToEnd(arm, tcp_target, end_target);
    if (Arm_SetNumericIkTarget(arm, end_target, NULL) == ARM_IK_OK)
    {
        arm->ik_rc.align_pending = 0U;
    }
}

/* 按状态选择目标来源，限位也在这里收口：
 *   ENABLE：首次进入锁存限位、对齐观测并清 PID，之后目标持续跟随观测并被限位截断
 *   HOST：首次进入锁存限位、对齐观测并清 PID，之后目标来自上位机并被限位截断
 *   IK：首次进入以当前 TCP 位姿建立目标，之后遥控器六维输入驱动数值 IK
 *   TEST：首次进入锁存限位并对齐观测，之后 CH1 增量调整选中关节，CH4 循环切换关节
 *   其他：目标跟随观测
 * 限位不在运行中重算，避免实际角跨圈后整个允许区间跟着跳到下一圈 */
/* Rate-limit the commanded joint target, not the measured joint velocity. */
static void Arm_LimitTargetStep(Arm_t *arm)
{
    const float cycle_s = arm->config.param.traj.cycle_s;

    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];
        const uint8_t bit = (uint8_t)(1U << i);
        const float vmax = arm->config.param.limit[i].max_vel_dps;

        ctrl->mit_target_dps = 0.0f;
        if (arm->state == ARM_HOST &&
            (arm->host.host_closed_loop_mask & bit) == 0U)
        {
            continue;
        }
        if (vmax > 0.0f)
        {
            const float max_step_deg = vmax * cycle_s;
            const float low = ctrl->target_cmd_deg - max_step_deg;
            const float high = ctrl->target_cmd_deg + max_step_deg;

            const float previous = ctrl->target_cmd_deg;
            ctrl->target_cmd_deg = DoubleEdgeLimiter(ctrl->target_deg, low, high);
            if (arm->config.param.mit_track_velocity && cycle_s > 0.0f && arm->state != ARM_SPD_TEST)
                ctrl->mit_target_dps = DoubleEdgeLimiter((ctrl->target_cmd_deg - previous) / cycle_s, -vmax, vmax);
        }
        else
        {
            ctrl->target_cmd_deg = ctrl->target_deg;
        }
    }
}

void Arm_UpdateTarget(Arm_t *arm)
{
    switch (arm->state)
    {
    case ARM_AUTO3:
        Arm_UpdateAuto3Target(arm);
        break;

    case ARM_AUTO2:
        Arm_UpdateAuto2Target(arm);
        break;

    case ARM_AUTO1:
        Arm_UpdateAuto1Target(arm);
        break;

    case ARM_SERVANT:
        if (arm->host.ctrl_align_pending != 0U)
        {
            Arm_AlignJointTarget(arm);
            arm->host.ctrl_align_pending = 0U;
        }
        for (uint8_t i = 0U; i < Arm_JointCount(arm); ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];
            ctrl->target_deg = DoubleEdgeLimiter(arm->servant_target_deg[i],
                                                 ctrl->limit_min_deg, ctrl->limit_max_deg);
        }
        break;

    case ARM_ENABLE:
        if (arm->host.ctrl_align_pending != 0U)
        {
            Arm_AlignJointTarget(arm);
            arm->host.ctrl_align_pending = 0U;
        }
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

            ctrl->target_deg = DoubleEdgeLimiter(arm->observer.joint_deg[i],
                                                 ctrl->limit_min_deg,
                                                 ctrl->limit_max_deg);
        }
        break;

    case ARM_HOST:
        if (arm->host.host_align_pending != 0U)
        {
            Arm_AlignHostTarget(arm);
            arm->host.host_align_pending = 0U;
            arm->host.ctrl_align_pending = 0U;
        }
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

            ctrl->target_deg = DoubleEdgeLimiter(ctrl->target_deg,
                                                 ctrl->limit_min_deg,
                                                 ctrl->limit_max_deg);
        }
        break;

    case ARM_IK:
        if (arm->ik_rc.align_pending != 0U)
        {
            Arm_InitRcIkTarget(arm);
            break;
        }
        Arm_UpdateRcIkTarget(arm);
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

            ctrl->target_deg = DoubleEdgeLimiter(ctrl->target_deg,
                                                 ctrl->limit_min_deg,
                                                 ctrl->limit_max_deg);
        }
        break;

    case ARM_POS_TEST:
        if (arm->test.align_pending != 0U)
        {
            Arm_AlignJointTarget(arm);
            arm->test.align_pending = 0U;
            arm->host.ctrl_align_pending = 0U;
            break;
        }
        Arm_UpdateTestTarget(arm);
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

            ctrl->target_deg = DoubleEdgeLimiter(ctrl->target_deg,
                                                 ctrl->limit_min_deg,
                                                 ctrl->limit_max_deg);
        }
        break;

    case ARM_SPD_TEST:
        if (arm->spd_test.align_pending != 0U)
        {
            Arm_AlignSpdTest(arm);
            arm->spd_test.align_pending = 0U;
            arm->host.ctrl_align_pending = 0U;
            break;
        }
        Arm_UpdateSpdTestTarget(arm);
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

            ctrl->target_deg = DoubleEdgeLimiter(ctrl->target_deg,
                                                 ctrl->limit_min_deg,
                                                 ctrl->limit_max_deg);
        }
        break;

    case ARM_FORCE_TEST:
        /* 关节全部开环，只需要首次进入时锁存多圈限位（限位保护要用），目标跟随观测 */
        if (arm->force_test.align_pending != 0U)
        {
            Arm_AlignJointTarget(arm);
            arm->force_test.align_pending = 0U;
            arm->host.ctrl_align_pending = 0U;
            break;
        }
        Arm_TrackJointTarget(arm);
        break;

    case ARM_TRAJ:
        if (arm->traj.align_pending != 0U)
        {
            Arm_AlignJointTarget(arm);
            arm->traj.align_pending = 0U;
            arm->host.ctrl_align_pending = 0U;
            break;
        }
        Arm_UpdateTrajTarget(arm);
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

            ctrl->target_deg = DoubleEdgeLimiter(ctrl->target_deg,
                                                 ctrl->limit_min_deg,
                                                 ctrl->limit_max_deg);
        }
        break;

    case ARM_TRAJ_CART:
        if (arm->traj_cart.align_pending != 0U)
        {
            Arm_InitTrajCart(arm);
            break;
        }
        Arm_UpdateTrajCartTarget(arm);
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];

            ctrl->target_deg = DoubleEdgeLimiter(ctrl->target_deg,
                                                 ctrl->limit_min_deg,
                                                 ctrl->limit_max_deg);
        }
        break;

    default:
        Arm_TrackJointTarget(arm);
        break;
    }

    Arm_LimitTargetStep(arm);
}

/* 位置 P 项预算：软件 Kp 按度，原生 MIT Kp 按弧度。多圈误差不折回单圈。 */
static float Arm_LimitPositionTarget(float target, float measured, float kp, float budget, bool mit)
{
    if (!(budget > 0.0f) || !isfinite(budget) || !isfinite(kp))
        return measured;
    if (kp == 0.0f) return target; /* 纯 I/D 无位置比例项 */
    const float max_error = budget / fabsf(kp) * (mit ? MOTOR_RAD_TO_DEG : 1.0f);
    return DoubleEdgeLimiter(target, measured - max_error, measured + max_error);
}

static bool Arm_PrepareMit(Arm_t *arm, uint8_t i)
{
    const Motor_t *motor = arm->config.motor.joint[i];
    ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];
    const float kp = arm->config.param.mit_gain[i].kp;
    const float kd = arm->config.param.mit_gain[i].kd;
    const float direction = arm->config.param.direction[i] < 0 ? -1.0f : 1.0f;
    if (arm->config.param.use_differential ||
        motor->motorcmd.control_mode != MODE_MIT || !motor->motorops.mit_position ||
        motor->feedback.status != MOTOR_ENABLED || direction != Motor_Direction(motor) ||
        !(arm->config.param.mit_gain[i].position_max > 0.0f) || !isfinite(arm->config.param.mit_gain[i].position_max) ||
        !(kp >= 500.0f / 4095.0f && kp <= 500.0f && kd >= 5.0f / 4095.0f && kd <= 5.0f))
        return false;
    return motor->motorops.mit_position(motor, direction * ctrl->motor_target_deg * MOTOR_DEG_TO_RAD,
        &ctrl->mit_position_rad);
}

/* 统一关节角度环：内部按状态选择闭环关节，不再区分普通控制和 HOST 控制
 *   ENABLE：力矩轴 PID + 重力前馈，位置轴直接使用关节目标
 *   HOST：闭环力矩轴 PID + 重力前馈；开环轴只保留重力前馈
 *   IK：全部关节闭环，目标由数值 IK 按 TCP 六维输入推进
 *   TEST：仅由 CH1 修改当前选中关节目标，各轴按自身控制模式执行
 *   其他：发零指令
 * 目标与限位已由 Arm_UpdateTarget 准备，这里不重复更新目标
 * 误差不做最短路径折叠；控制输出写进各电机并发送 */
void Arm_JointControl(Arm_t *arm)
{
    if (arm->state != ARM_ENABLE && arm->state != ARM_SERVANT && arm->state != ARM_HOST &&
        arm->state != ARM_IK && arm->state != ARM_POS_TEST &&
        arm->state != ARM_TRAJ && arm->state != ARM_TRAJ_CART &&
        arm->state != ARM_SPD_TEST && arm->state != ARM_FORCE_TEST &&
        arm->state != ARM_AUTO1 && arm->state != ARM_AUTO2 && arm->state != ARM_AUTO3)
    {
        Arm_SendZeroCommand(arm);
        return;
    }

    /* 关节目标换算成电机目标，下面的 PID 全部在电机空间里算 */
    Arm_JointTargetToMotor(arm);
    if (arm->state == ARM_SPD_TEST)
    {
        /* 速度测试里角度环直接在锁存的电机角上算，不经过差速腕的关节 -> 电机换算，避免被测电机动时带动另一个电机反向补偿 */
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            arm->joint_ctrl[i].motor_target_deg = arm->spd_test.motor_hold_deg[i];
        }
    }

    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];
        Motor_t *motor = arm->config.motor.joint[i];
        ctrl->mit_active = false;
        float position_torque = 0.0f;
        const float observed_deg = arm->observer.motor_deg[i];
        const bool position_mode = motor->motorcmd.control_mode == MODE_POSITION;
        if (position_mode)
        {
            PIDReset(&ctrl->speed_limit_pid);
        }
#if ARM_AUTO1_GRAVITY_ONLY
        if (arm->state == ARM_AUTO1)
        {
            PIDReset(&ctrl->pid);
            PIDReset(&ctrl->spd_pid);
            ctrl->output = 0.0f;
            if (!position_mode)
            {
#if ARM_GRAVITY_OUTPUT
                ctrl->output = Arm_AddGravity(arm, i, 0.0f);
#endif
                ctrl->output = Arm_LimitPureTorque(arm, i, ctrl->output);
            }
            continue;
        }
#endif
        const uint8_t bit = (uint8_t)(1U << i);
        const bool spd_test = arm->state == ARM_SPD_TEST;
        const bool speed_loop = spd_test && (arm->spd_test.speed_mask & bit) != 0U;
        const bool closed_loop =
            (arm->state == ARM_ENABLE) || (arm->state == ARM_SERVANT) || (arm->state == ARM_IK) ||
            (arm->state == ARM_POS_TEST) || (arm->state == ARM_TRAJ) ||
            (arm->state == ARM_TRAJ_CART) ||
            (arm->state == ARM_AUTO1) || (arm->state == ARM_AUTO2) || (arm->state == ARM_AUTO3) ||
            (spd_test && (arm->spd_test.hold_mask & bit) != 0U) ||
            ((arm->host.host_closed_loop_mask & bit) != 0U);

        if (position_mode)
        {
            /* The LK driver owns the position loop; do not stack the Arm PID on it. */
            ctrl->output = 0.0f;
            PIDReset(&ctrl->pid);
            PIDReset(&ctrl->spd_pid);
        }
        else if (speed_loop)
        {
            /* 速度环：目标和反馈都在电机方向，输出口径同角度环（N*m），之后叠重力前馈并统一限幅 */
            ctrl->output = PIDUpdate(&ctrl->spd_pid,
                                     ctrl->speed_target_dps - arm->observer.motor_omega_dps[i]);
            PIDReset(&ctrl->pid);
        }
        else if (closed_loop)
        {
            const bool mit = arm->config.param.native_mit;
            const float kp = mit ? arm->config.param.mit_gain[i].kp : ctrl->pid.kp;
            const float requested = ctrl->motor_target_deg;
            ctrl->motor_target_deg = Arm_LimitPositionTarget(requested, observed_deg, kp,
                mit ? arm->config.param.mit_gain[i].position_max : ctrl->pid.output_max, mit);
            if (ctrl->motor_target_deg != requested)
            {
                /* 不让堵转期间的斜坡继续积累；差速腕和测速锁角不能直接写回关节空间。 */
                if (!arm->config.param.use_differential && !spd_test)
                    ctrl->target_cmd_deg = ctrl->motor_target_deg;
                ctrl->mit_target_dps = 0.0f;
            }
            if (mit)
            {
                /* 位置环只由驱动器执行；参数无效时不发 PD，不切换到 MCU PID。 */
                ctrl->mit_active = Arm_PrepareMit(arm, i);
                PIDReset(&ctrl->pid);
                ctrl->output = 0.0f;
            }
            else
            {
                ctrl->output = 0.0f;
                if (ctrl->pid.output_max > 0.0f && isfinite(ctrl->pid.output_max))
                    position_torque = PIDUpdate(&ctrl->pid, ctrl->motor_target_deg - observed_deg);
                else
                    PIDReset(&ctrl->pid);
            }
            PIDReset(&ctrl->spd_pid);
        }
        else
        {
            ctrl->output = 0.0f;
            PIDReset(&ctrl->pid);
            PIDReset(&ctrl->spd_pid);
        }
#if ARM_GRAVITY_OUTPUT
        if (!position_mode)
        {
            ctrl->output = Arm_AddGravity(arm, i, ctrl->output);
        }
#endif
#if ARM_FRICTION_OUTPUT
        if (!position_mode)
        {
            ctrl->output = Arm_AddFriction(arm, i, ctrl->output);
        }
#endif
#if ARM_EXTFORCE_OUTPUT
        if (!position_mode)
        {
            ctrl->output = Arm_AddExtForce(arm, i, ctrl->output);
        }
#endif
        if (!position_mode)
        {
            /* 软件位置 PID 已独立限幅；原生 MIT 的位置项由驱动器执行。 */
            const float sum = position_torque + Arm_LimitPureTorque(arm, i, ctrl->output);
            ctrl->output = isfinite(sum) ? sum : 0.0f;
        }
    }
    Arm_SendJointCommand(arm);
}

/*--------------------------------------通信--------------------------------------*/
/* 按电机当前控制模式把关节目标和力矩写到对应字段，不整体清零。 */
static void Arm_WriteJointCommand(const Arm_t *arm, uint8_t joint, bool active)
{
    Motor_t *motor = arm->config.motor.joint[joint];

    if (motor == NULL)
    {
        return;
    }

    MotorCmd_t *cmd = &motor->motorcmd;
    switch (cmd->control_mode)
    {
    case MODE_POSITION:
        if (active)
        {
            const float direction =
                arm->config.param.direction[joint] < 0 ? -1.0f : 1.0f;

            cmd->position = direction * arm->joint_ctrl[joint].motor_target_deg *
                            MOTOR_DEG_TO_RAD;
        }
        break;
    case MODE_MIT:
        cmd->position = 0.0f;
        cmd->velocity = 0.0f;
        cmd->kp = 0.0f;
        cmd->kd = 0.0f;
        if (active && arm->joint_ctrl[joint].mit_active)
        {
            cmd->position = arm->joint_ctrl[joint].mit_position_rad;
            cmd->velocity = Motor_Direction(motor) * arm->joint_ctrl[joint].mit_target_dps * MOTOR_DEG_TO_RAD;
            cmd->kp = arm->config.param.mit_gain[joint].kp;
            cmd->kd = arm->config.param.mit_gain[joint].kd;
        }
        /* torque 的方向由 DMMotor_SendCommand 处理，不能重复取反。 */
        cmd->torque = arm->joint_ctrl[joint].output;
        break;
    case MODE_TORQUE:
        cmd->torque = arm->joint_ctrl[joint].output;
        break;
    case MODE_CURRENT:
        cmd->current = arm->joint_ctrl[joint].output;
        break;
    default:
        break;
    }
}

static void Arm_SendZeroMotor(Motor_t *motor)
{
    if (motor == NULL || motor->motorops.sendcommand == NULL)
    {
        return;
    }
    /* 指令整体清零，只保留初始化时定下的控制模式 */
    const ControlMode_t mode = motor->motorcmd.control_mode;
    memset(&motor->motorcmd, 0, sizeof(motor->motorcmd));
    motor->motorcmd.control_mode = mode;
    motor->motorops.sendcommand(motor);
}

void Arm_SendZeroCommand(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        arm->joint_ctrl[i].mit_active = false;
        PIDReset(&arm->joint_ctrl[i].speed_limit_pid);
        Motor_t *motor = arm->config.motor.joint[i];
        if (motor->motorcmd.control_mode == MODE_POSITION)
        {
            /* Do not stream 0x81 in protection: it causes LK nodes to stop
             * answering 0x92 between Stop and Run. */
            if (motor->motorops.requestfeedback != NULL)
            {
                motor->motorops.requestfeedback(motor);
            }
            continue;
        }
        Arm_SendZeroMotor(motor);
    }
    Arm_SendZeroMotor(arm->config.motor.tcp_motor);
}

/* 腰电机：参考 gimbal 拨盘 Task_Stir 的位置速度模式逻辑。
 * 控制计算每周期做，位置速度命令 100Hz；
 * 所有非保护状态下发目标位置（rad）和限速（rad/s），首次使能发 enable；
 * 进入保护或配置无效时 disable+clearerror，之后 100Hz 发 position=0/velocity=0 取反馈。 */
void Arm_WaistControl(Arm_t *arm)
{
    Motor_t *waist = arm->config.motor.waist_motor;
    if (waist == NULL || waist->motorops.sendcommand == NULL)
    {
        return;
    }
    ArmWaistCtrl_t *wc = &arm->waist_ctrl;
    uint32_t cycle_ms = (uint32_t)(arm->config.param.traj.cycle_s * 1000.0f + 0.5f);
    if (cycle_ms == 0U)
    {
        cycle_ms = 2U;
    }
    wc->elapsed_ms += cycle_ms;

    const ArmWaistParam_t *param = &arm->config.param.waist;
    const bool active = (arm->state != ARM_PROTECTED) &&
                        waist->motorcmd.control_mode == MODE_POSITION &&
                        isfinite(param->target_deg) && isfinite(param->speed_dps) &&
                        param->speed_dps > 0.0f;
    if (active)
    {
        if (!wc->driving)
        {
            if (waist->motorops.enable != NULL)
            {
                waist->motorops.enable(waist);
            }
            wc->driving = 1U;
            wc->elapsed_ms = 0U;
        }
        else if (wc->elapsed_ms < 10U)
        {
            return;
        }
        if (waist->feedback.status == MOTOR_DISABLED && waist->motorops.enable != NULL)
        {
            waist->motorops.enable(waist);
        }
        const ControlMode_t mode = waist->motorcmd.control_mode;
        memset(&waist->motorcmd, 0, sizeof(waist->motorcmd));
        waist->motorcmd.control_mode = mode;
        waist->motorcmd.position =
            Motor_Direction(waist) * param->target_deg * MOTOR_DEG_TO_RAD;
        waist->motorcmd.velocity = fabsf(param->speed_dps) * MOTOR_DEG_TO_RAD;
        waist->motorops.sendcommand(waist);
        wc->elapsed_ms = 0U;
    }
    else
    {
        if (wc->driving)
        {
            if (waist->motorops.disable != NULL)
            {
                waist->motorops.disable(waist);
            }
            if (waist->motorops.clearerror != NULL)
            {
                waist->motorops.clearerror(waist);
            }
            wc->driving = 0U;
            wc->elapsed_ms = 0U;
        }
        if (wc->elapsed_ms < 10U)
        {
            return;
        }
        const ControlMode_t mode = waist->motorcmd.control_mode;
        memset(&waist->motorcmd, 0, sizeof(waist->motorcmd));
        waist->motorcmd.control_mode = mode;
        waist->motorcmd.position = 0.0f;
        waist->motorcmd.velocity = 0.0f;
        waist->motorops.sendcommand(waist);
        wc->elapsed_ms = 0U;
    }
}

/* 夹爪 tcp_motor：指令整体清零后只写状态机算出的力矩（MIT 的 kp/kd 为 0，纯力矩）；保护态力矩为零 */
static void Arm_SendGripperCommand(Arm_t *arm)
{
    Motor_t *tcp = arm->config.motor.tcp_motor;

    if (tcp == NULL || tcp->motorops.sendcommand == NULL)
    {
        return;
    }
    const ControlMode_t mode = tcp->motorcmd.control_mode;

    memset(&tcp->motorcmd, 0, sizeof(tcp->motorcmd));
    tcp->motorcmd.control_mode = mode;
    if (arm->state != ARM_PROTECTED)
    {
        if (tcp->feedback.status == MOTOR_DISABLED && tcp->motorops.enable != NULL)
        {
            tcp->motorops.enable(tcp);
        }
        if (mode == MODE_MIT || mode == MODE_TORQUE)
        {
            tcp->motorcmd.torque = arm->gripper.torque_cmd;
        }
    }
    tcp->motorops.sendcommand(tcp);
}

void Arm_SendJointCommand(Arm_t *arm)
{
    /* 先写完所有关节再统一发送：同一 RM 电机组的关节共用一帧，边走边发会带出旧值 */
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        const bool active =
            arm->state == ARM_ENABLE || arm->state == ARM_SERVANT || arm->state == ARM_IK ||
            arm->state == ARM_POS_TEST || arm->state == ARM_TRAJ ||
            arm->state == ARM_TRAJ_CART || arm->state == ARM_SPD_TEST ||
            arm->state == ARM_FORCE_TEST ||
            arm->state == ARM_AUTO1 || arm->state == ARM_AUTO2 || arm->state == ARM_AUTO3 ||
            (arm->state == ARM_HOST &&
             (arm->host.host_closed_loop_mask & (uint8_t)(1U << i)) != 0U);

        Arm_WriteJointCommand(arm, i, active);
    }
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        Motor_t *motor = arm->config.motor.joint[i];

        if (motor != NULL)
        {
            /* 使能帧在状态边沿只发一次，若被 CAN 发送挤掉会永久失能；持续失能时补发使能 */
            if (motor->feedback.status == MOTOR_DISABLED && motor->motorops.enable != NULL)
            {
                motor->motorops.enable(motor);
            }
            motor->motorops.sendcommand(motor);
        }
    }
    Arm_SendGripperCommand(arm);
}

void Arm_SendEnableCommand(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        Motor_t *motor = arm->config.motor.joint[i];

        if (motor->motorops.enable != NULL)
        {
            motor->motorops.enable(motor);
        }
    }
    Motor_t *tcp = arm->config.motor.tcp_motor;
    if (tcp != NULL && tcp->motorops.enable != NULL)
    {
        tcp->motorops.enable(tcp);
    }
}

void Arm_SendDisableCommand(Arm_t *arm)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        Motor_t *motor = arm->config.motor.joint[i];

        if (motor != NULL && motor->motorops.disable != NULL)
        {
            motor->motorops.disable(motor);
        }
    }
    Motor_t *tcp = arm->config.motor.tcp_motor;
    if (tcp != NULL && tcp->motorops.disable != NULL)
    {
        tcp->motorops.disable(tcp);
    }
}
