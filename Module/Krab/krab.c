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
    if (!k || !cfg || !cfg->periph.can || !cfg->periph.joint_can) return false;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        if (!cfg->motor.wheel[i] || !cfg->motor.joint[i]) return false;
    }
    *k = (Krab_t){.config = *cfg};
    const KrabParam_t *p = &k->config.param;
    if (!Mecanum_Init(&k->drive, p->geometry)) return false;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *motor = &k->config.motor.wheel[i]->base;
        motor->motorcmd.current = 0;
        if (!Motor_BindCan(motor, k->config.periph.can)) return false;
        if (!Motor_BindCan(&k->config.motor.joint[i]->base, k->config.periph.joint_can)) return false;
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
        o->joint_angle_rad[i] = joint->feedback.abs_angle_rad;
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

static void Krab_SendJointCommand(Krab_t *krab)
{
    // 调试阶段只发送 MIT 零指令，不施加刚度、阻尼或前馈力矩。零物理量由 DM 驱动编码，不能直接发全零帧。
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *motor = &krab->config.motor.joint[i]->base;
        motor->motorcmd = (MotorCmd_t){
            .control_mode = MODE_MIT,
            .position = 0.0f, .velocity = 0.0f,
            .kp = 0.0f, .kd = 0.0f, .torque = 0.0f,
        };
    }
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        Motor_t *motor = &krab->config.motor.joint[i]->base;
        motor->motorops.sendcommand(motor);
    }
}

static void Krab_JointControl(Krab_t *k)
{
    // 上电、退出正常模式、故障时各发一次失能。故障后必须重新经过保护。
    bool fault = false, ready = true;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        const Motor_t *m = &k->config.motor.joint[i]->base;
        fault |= m->feedback.error_id != 0U;
        ready &= m->feedback_angle_valid && m->feedback.status == MOTOR_ENABLED;
    }
    if (k->state != KRAB_NORMAL || k->joint_phase == JOINT_LOCKED ||
        (k->joint_phase == JOINT_CLEARED && fault) ||
        (k->joint_phase == JOINT_RUNNING && (!ready || fault)) ||
        (k->joint_phase == JOINT_STARTING && (fault ||
         (uint32_t)(BSP_Timer_GetTickMs() - k->joint_enable_ms) > MOTOR_FEEDBACK_TIMEOUT_MS))) {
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
