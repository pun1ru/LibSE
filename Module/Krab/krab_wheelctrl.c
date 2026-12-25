#include "krab_wheelctrl.h"
#include "bsp_timer.h"
#include <math.h>

static void Krab_Stop(Krab_t *k)
{
    k->state = KRAB_PROTECTED;
    k->chassis_input = (ChassisTwist_t){0};
    k->power = (ChassisPowerResult_t){0};
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        PIDReset(&k->wheel.speed_pid[i]);
        k->wheel.target.speed_mps[i] = k->wheel.target_rpm[i] = 0;
        k->wheel.request_raw[i] = k->wheel.output_raw[i] = 0;
    }
}

void Krab_UpdateTarget(Krab_t *k)
{
    if (!k || !k->initialized) return;
    const KrabInput_t *in = &k->input;
    if (!k->observer.online || in->state != KRAB_NORMAL || !isfinite(in->vx_mps) ||
        !isfinite(in->vy_mps) || !isfinite(in->wz_radps) || (in->gimbal_frame && !isfinite(in->yaw_rad))) {
        Krab_Stop(k);
        return;
    }
    k->state = KRAB_NORMAL;
    k->chassis_input = (ChassisTwist_t){in->vx_mps, in->vy_mps, in->wz_radps};
    if (in->gimbal_frame) {
        const float c = cosf(in->yaw_rad), s = sinf(in->yaw_rad);
        k->chassis_input.vx_mps = c * in->vx_mps - s * in->vy_mps;
        k->chassis_input.vy_mps = s * in->vx_mps + c * in->vy_mps;
    }
    Chassis_Inverse(&k->drive.base, &k->chassis_input, &k->wheel.target);
}

static void Krab_WheelSpeedControl(Krab_t *k)
{
    const KrabParam_t *p = &k->config.param;
    KrabWheelControl_t *w = &k->wheel;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        w->target_rpm[i] = w->target.speed_mps[i] * MOTOR_RADS_TO_RPM * k->config.motor.wheel[i]->base.gear_ratio / p->wheel_radius_m;
        if (!isfinite(w->target_rpm[i])) { Krab_Stop(k); return; }
        const float pd = PIDUpdate(&w->speed_pid[i], w->target_rpm[i] - k->observer.motor_rpm[i]);
        const float raw = pd + p->feedforward_raw_per_mps * w->target.speed_mps[i];
        if (!isfinite(raw)) { Krab_Stop(k); return; }
        w->request_raw[i] = limiter(raw, p->current_limit_raw);
    }
}

static void Krab_PowerLimit(Krab_t *k)
{
    const KrabParam_t *p = &k->config.param;
    KrabWheelControl_t *w = &k->wheel;
    const ChassisEnergyFeedback_t feedback = {
        .voltage_v = k->super_cap.feedback.voltage_v,
        .sample_ms = k->super_cap.feedback.sample_ms,
        .valid = k->super_cap.online,
    };
    const float budget_w = ChassisEnergy_Budget(&p->energy, &feedback, BSP_Timer_GetTickMs(), p->power_limit_w);
    k->power = ChassisPower_Limit(&p->power_model, &p->allocation, k->observer.motor_rpm,
                                  w->target_rpm, w->request_raw, budget_w);
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i)
        w->output_raw[i] = w->request_raw[i] * k->power.scale[i];
}

static void Krab_SendWheelCommand(Krab_t *k)
{
    // 在发送前统一门控，禁用时主动覆盖上一周期指令，仍可观察解算值。
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) {
        k->config.motor.wheel[i]->base.motorcmd.current =
            (k->state == KRAB_NORMAL && k->config.param.wheel_output_enabled &&
             (k->input.joint_mode == KRAB_JOINT_FREE || (k->joint.calibrated && k->joint.active))) ? k->wheel.output_raw[i] : 0.0f;
    }
    RMMotor_SendGroupCommand(k->config.motor.wheel[0]);
}

static void Krab_ComputeWheelOutput(Krab_t *krab)
{
    if (krab->state != KRAB_NORMAL) return;
    Krab_WheelSpeedControl(krab);
    // 速度环遇到非法目标时会进入保护，不再进行功率分配。
    if (krab->state == KRAB_NORMAL) Krab_PowerLimit(krab);
}

/* 保留独立计算接口，单独调用不发送 CAN。 */
void Krab_Control(Krab_t *krab)
{
    if (!krab || !krab->initialized) return;
    Krab_UpdateTarget(krab);
    Krab_ComputeWheelOutput(krab);
}

void Krab_WheelControl(Krab_t *krab)
{
    Krab_ComputeWheelOutput(krab);
    Krab_SendWheelCommand(krab);
}
