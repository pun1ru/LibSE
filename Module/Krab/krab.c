#include "krab.h"
#include "krab_wheelctrl.h"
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
        o->motor_rpm[i] = m->feedback.velocity_rpm * Motor_Direction(m);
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

void Krab_Run(Krab_t *krab)
{
    if (!krab || !krab->initialized) return;

    /*--------------------------------------观测--------------------------------------*/
    Krab_Estimate(krab);

    /*--------------------------------------控制与通信--------------------------------------*/
    Krab_UpdateTarget(krab);
    Krab_WheelControl(krab);
}
