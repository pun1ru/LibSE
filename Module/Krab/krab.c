#include "krab.h"
#include "bsp_timer.h"
#include "krab_wheelctrl.h"
#include "task.h"
#if CHASSIS_POWER_WHEELS != 4
#error Krab requires a four-wheel allocator
#endif
#include <math.h>

bool Krab_Init(Krab_t *k, const KrabConfig_t *cfg)
{
    if (!k || !cfg || !cfg->periph.can || !cfg->periph.joint_can || !cfg->param.joint) return false;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        if (!cfg->motor.wheel[i] || !cfg->motor.joint[i]) return false;
        const KrabJointParam_t *p = &cfg->param.joint[i];
        if ((p->direction != 1 && p->direction != -1) || !(p->limit.min_deg < p->limit.max_deg)) return false;
    }
    for (unsigned mode = KRAB_JOINT_FOLLOW; mode < KRAB_JOINT_MODE_COUNT; ++mode) {
        if (!isfinite(cfg->param.pose_deg[mode].front) || !isfinite(cfg->param.pose_deg[mode].rear)) return false;
    }
    if (!isfinite(cfg->param.stair1_rear_ff_nm) || !isfinite(cfg->param.follow_rate_dps) ||
        cfg->param.follow_rate_dps <= 0.0f) return false;
    const KrabHomeParam_t *h = &cfg->param.home;
    if (!(h->speed_dps < -h->stall_dps && h->stall_dps > 0 &&
          h->stall_nm > 0 && h->gain.output_max >= h->stall_nm &&
          h->rx_timeout_ms > 0 && h->rx_timeout_ms < h->stall_ms && h->stall_ms < h->timeout_ms)) return false;
    *k = (Krab_t){.config = *cfg};
    const KrabParam_t *p = &k->config.param;
    if (!Mecanum_Init(&k->drive, p->geometry)) return false;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *motor = &k->config.motor.wheel[i]->base;
        motor->motorcmd.current = 0;
        if (!Motor_BindCan(motor, k->config.periph.can)) return false;
        if (!Motor_BindCan(&k->config.motor.joint[i]->base, k->config.periph.joint_can)) return false;
        const KrabJointParam_t *j = &p->joint[i];
        PIDInitialize(&k->joint.home[i].speed_pid, h->gain.kp, h->gain.ki, h->gain.kd,
                      h->gain.d_alpha, h->gain.sum_error_max, h->gain.output_max);
        PIDInitialize(&k->joint.pid[i], j->gain.kp, j->gain.ki, j->gain.kd,
                      j->gain.d_alpha, j->gain.sum_error_max, j->gain.output_max);
        PIDInitialize(&k->wheel.speed_pid[i], p->speed[i].kp, 0, p->speed[i].kd,
                      p->speed[i].d_alpha, 0, p->current_limit_raw);
    }
    CanInstance_t *cap_can = k->config.periph.super_cap_can;
    if (cap_can && !SuperCap_BindCan(&k->super_cap, cap_can, k->config.periph.super_cap_rx_id))
        return false;
    k->initialized = true;
    return true;
}

void Krab_Input(Krab_t *k, const KrabInput_t *input)
{
    if (k) k->input = input ? *input : (KrabInput_t){0};
}

void Krab_InputUpdate(Krab_t *k)
{
    if (!k) return;
    KrabInput_t input = {.state = KRAB_PROTECTED};
    const KrabComm_t *comm = &k->config.comm;
    KrabCmdMail_t mail;
    if (comm->cmd_queue != NULL &&
        xQueuePeek(comm->cmd_queue, &mail, 0U) == pdPASS &&
        (TickType_t)(xTaskGetTickCount() - mail.publish_tick) <=
            pdMS_TO_TICKS(comm->cmd_timeout_ms))
    {
        input = mail.cmd;
    }
    Krab_Input(k, &input);
}

static void Krab_UpdateJointAngle(Krab_t *k)
{
    KrabObserver_t *o = &k->observer;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *joint = &k->config.motor.joint[i]->base;
        Motor_UpdateFeedbackStatus(joint);
        o->joint_online[i] = joint->feedback.status == MOTOR_ENABLED;
        const float direction = Motor_Direction(joint);
        o->joint_angle_rad[i] = joint->feedback.multi_angle_rad * direction;
        o->joint_abs_rad[i] = joint->feedback.abs_angle_rad * direction;
        if (!joint->feedback_angle_valid) k->joint.calibrated = false;
    }
    // Apply the same reference to all four axes, including on a feedback timeout.
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        if (k->joint.calibrated) o->joint_angle_rad[i] -= k->joint.home[i].zero_rad;
        const KrabJointParam_t *p = &k->config.param.joint[i];
        const float deg = o->joint_angle_rad[i] * MOTOR_RAD_TO_DEG;
        o->joint_out_of_range[i] = k->joint.calibrated &&
            (deg < p->limit.min_deg || deg > p->limit.max_deg);
    }
}

static void Krab_UpdateWheelSpeed(Krab_t *k)
{
    KrabObserver_t *o = &k->observer;
    o->online = true;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *m = &k->config.motor.wheel[i]->base;
        Motor_UpdateFeedbackStatus(m);
        /* 驱动发送时处理 inverse，反馈在此对齐到同一逻辑方向。 */
        const float direction = Motor_Direction(m);
        o->motor_rpm[i] = m->feedback.velocity_rpm * direction;
        o->wheel_angle_rad[i] = m->feedback.multi_angle_rad * direction / m->gear_ratio;
        if (m->feedback.status != MOTOR_ENABLED || !isfinite(o->motor_rpm[i])) o->online = false;
        o->wheels.speed_mps[i] = o->motor_rpm[i] * MOTOR_RPM_TO_RADS * k->config.param.wheel_radius_m / m->gear_ratio;
    }
}

static void Krab_ForwardKinematics(Krab_t *k)
{
    KrabObserver_t *o = &k->observer;
    if (o->online) Chassis_Forward(&k->drive.base, &o->wheels, &o->chassis);
    else o->chassis = (ChassisTwist_t){0};
}

void Krab_Estimate(Krab_t *krab)
{
    if (!krab || !krab->initialized) return;
    const ChassisEnergyConfig_t *energy = &krab->config.param.energy;
    SuperCap_Update(&krab->super_cap, energy->timeout_ms, energy->max_valid_v);
    Krab_UpdateJointAngle(krab);
    Krab_UpdateWheelSpeed(krab);
    Krab_ForwardKinematics(krab);
}

// Count consecutive low-speed, reverse-loaded feedback samples.
static float Krab_HomeAxis(Krab_t *k, unsigned i, uint32_t now)
{
    const KrabHomeParam_t *p = &k->config.param.home;
    KrabHomeAxis_t *a = &k->joint.home[i];
    const Motor_t *m = &k->config.motor.joint[i]->base;
    if (a->done) return 0.0f;
    if (a->last_frame == m->last_feedback_timestamp) return a->speed_pid.output;
    a->last_frame = m->last_feedback_timestamp;
    const float speed = m->feedback.omega_rads * Motor_Direction(m) * MOTOR_RAD_TO_DEG;
    const float angle = k->observer.joint_angle_rad[i];
    const float load = -m->feedback.torque_nm * Motor_Direction(m);
    if (fabsf(speed) > p->stall_dps || load < p->stall_nm) {
        a->timing = false;
    } else if (!a->timing) {
        a->timing = true;
        a->stall_start_ms = now;
    } else if ((uint32_t)(now - a->stall_start_ms) >= p->stall_ms) {
        a->zero_rad = angle;
        a->done = true;
        PIDReset(&a->speed_pid);
        return 0.0f;
    }
    return PIDUpdate(&a->speed_pid, p->speed_dps - speed);
}

static void Krab_StartHome(Krab_t *k)
{
    k->joint.homing = true;
    k->joint.home_start_ms = BSP_Timer_GetTickMs();
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        KrabHomeAxis_t *a = &k->joint.home[i];
        PIDReset(&a->speed_pid);
        a->timing = a->done = false;
        a->last_frame = k->config.motor.joint[i]->base.last_feedback_timestamp;
    }
}

static void Krab_SendJointCommand(Krab_t *krab)
{
    const KrabJointMode_t mode = krab->input.joint_mode;
    const bool running = krab->joint_phase == JOINT_RUNNING;
    const bool follow = running && mode == KRAB_JOINT_FOLLOW;
    const bool closed_loop = running && krab->joint.calibrated &&
                             mode > KRAB_JOINT_FREE && mode < KRAB_JOINT_MODE_COUNT;
    if (follow && !krab->joint.calibrated && !krab->joint.homing) Krab_StartHome(krab);
    if (!follow) krab->joint.homing = false;
    bool complete = krab->joint.homing;
    const uint32_t now = BSP_Timer_GetTickMs();
    const uint32_t elapsed = now - krab->joint.last_ms;
    const float step = krab->config.param.follow_rate_dps * 0.001f * (elapsed > 10U ? 10U : elapsed);
    krab->joint.last_ms = now;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *motor = &krab->config.motor.joint[i]->base;
        PIDStruct *pid = &krab->joint.pid[i];
        const float angle = krab->observer.joint_angle_rad[i] * MOTOR_RAD_TO_DEG;
        float *target = &krab->joint.target_deg[i];
        float torque = 0.0f;
        if (krab->joint.homing) {
            torque = Krab_HomeAxis(krab, i, now);
            complete &= krab->joint.home[i].done;
        } else if (!closed_loop || !krab->joint.active) {
            PIDReset(pid);
            *target = angle;
        } else {
            const KrabJointParam_t *p = &krab->config.param.joint[i];
            const float pose = (i == KRAB_FL || i == KRAB_FR) ? krab->config.param.pose_deg[mode].front
                                                              : krab->config.param.pose_deg[mode].rear;
            const float goal = fminf(p->limit.max_deg, fmaxf(p->limit.min_deg, pose));
            *target += fminf(step, fmaxf(-step, goal - *target));
            torque = PIDUpdate(pid, *target - angle);
            if (mode == KRAB_JOINT_STAIR1 && (i == KRAB_BR || i == KRAB_BL)) {
                torque += krab->config.param.stair1_rear_ff_nm;
                torque = fminf(p->gain.output_max, fmaxf(-p->gain.output_max, torque));
            }
            if ((angle <= p->limit.min_deg && torque < 0.0f) ||
                (angle >= p->limit.max_deg && torque > 0.0f)) torque = 0.0f;
        }
        motor->motorcmd = (MotorCmd_t){.control_mode = MODE_MIT, .torque = torque};
    }
    krab->joint.active = closed_loop;
    if (complete) {
        for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i)
            krab->observer.joint_angle_rad[i] -= krab->joint.home[i].zero_rad;
        krab->joint.calibrated = true;
        krab->joint.homing = false;
    }
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *motor = &krab->config.motor.joint[i]->base;
        if (krab->joint.home_fault) motor->motorcmd.torque = 0.0f;
        motor->motorops.sendcommand(motor);
    }
}

static void Krab_JointControl(Krab_t *k)
{
    // 上电、退出正常模式、故障时各发一次失能。故障后必须重新经过保护。
    const uint32_t now = BSP_Timer_GetTickMs();
    const KrabHomeParam_t *home = &k->config.param.home;
    if (k->input.joint_mode != KRAB_JOINT_FOLLOW) k->joint.homing = false;
    if (k->input.state == KRAB_PROTECTED) k->joint.home_fault = false;
    if (k->joint.homing && (uint32_t)(now - k->joint.home_start_ms) >= home->timeout_ms)
        k->joint.home_fault = true;
    bool fault = k->joint.home_fault, ready = true;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        const Motor_t *m = &k->config.motor.joint[i]->base;
        ready &= m->feedback_angle_valid && m->feedback.status == MOTOR_ENABLED;
        fault |= m->feedback.error_id != 0U;
        if (k->input.joint_mode != KRAB_JOINT_FREE && m->feedback_angle_valid && m->feedback.status == MOTOR_ENABLED) {
            if (!isfinite(m->feedback.omega_rads) || !isfinite(m->feedback.torque_nm) ||
                !isfinite(k->observer.joint_angle_rad[i]) || !isfinite(k->observer.joint_abs_rad[i]) ||
                (!k->joint.calibrated && (uint32_t)(now - m->last_feedback_ms) > home->rx_timeout_ms)) {
                k->joint.home_fault = fault = true;
            }
            if (!k->joint.calibrated) continue;
            const KrabJointParam_t *p = &k->config.param.joint[i];
            const float deg = k->observer.joint_angle_rad[i] * MOTOR_RAD_TO_DEG;
            // Allow encoder noise at the stop, but reject wrapped angles.
            fault |= !isfinite(deg) || deg < p->limit.min_deg - 1.0f || deg > p->limit.max_deg + 1.0f;
        }
    }
    if (k->state != KRAB_NORMAL || k->joint_phase == JOINT_LOCKED ||
        (k->joint_phase == JOINT_CLEARED && fault) ||
        (k->joint_phase == JOINT_RUNNING && (!ready || fault)) ||
        (k->joint_phase == JOINT_STARTING && (fault ||
         (uint32_t)(BSP_Timer_GetTickMs() - k->joint_enable_ms) > MOTOR_FEEDBACK_TIMEOUT_MS))) {
        k->joint.homing = k->joint.active = false;
        if (k->joint_phase != JOINT_OFF && k->joint_phase != JOINT_LOCKED) {
            for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
                Motor_t *m = &k->config.motor.joint[i]->base;
                m->motorops.disable(m);
            }
        }
        k->joint_phase = k->input.state == KRAB_NORMAL ? JOINT_LOCKED : JOINT_OFF;
        // 保护时保持失能，周期发送 MIT 零指令以获取反馈；故障锁定时不发送。
        if (k->joint_phase == JOINT_OFF) Krab_SendJointCommand(k);
        return;
    }
    if (k->joint_phase == JOINT_BOOT || k->joint_phase == JOINT_OFF) {
        for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
            Motor_t *m = &k->config.motor.joint[i]->base;
            m->motorops.clearerror(m);
        }
        k->joint_phase = JOINT_CLEARED;
        return;
    }
    if (k->joint_phase == JOINT_CLEARED) {
        for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
            Motor_t *m = &k->config.motor.joint[i]->base;
            m->motorops.enable(m);
        }
        k->joint_enable_ms = BSP_Timer_GetTickMs();
        k->joint_phase = JOINT_STARTING;
        return;
    }
    if (ready) k->joint_phase = JOINT_RUNNING;
    Krab_SendJointCommand(k);
}

void Krab_Run(Krab_t *krab)
{
    if (!krab || !krab->initialized) return;

    /*--------------------------------------输入--------------------------------------*/
    Krab_InputUpdate(krab);

    /*--------------------------------------观测--------------------------------------*/
    Krab_Estimate(krab);

    /*--------------------------------------控制与通信--------------------------------------*/
    Krab_UpdateTarget(krab);
    Krab_WheelControl(krab);
    Krab_JointControl(krab);
}
