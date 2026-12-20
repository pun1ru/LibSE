#ifndef LIBSE_FIXED_WHEEL_H
#define LIBSE_FIXED_WHEEL_H
#include "chassis_kinematics.h"

/* 固定 45° 布局共用符号矩阵，麦轮和全向轮的速度投影不同。 */
static void FixedInverse(const Chassis_t *base, const ChassisTwist_t *v, ChassisWheels_t *out, float projection)
{
    const float x = v->vx_mps, y = v->vy_mps;
    const float r = (base->geometry.half_length_m + base->geometry.half_width_m) * v->wz_radps;
    out->speed_mps[CHASSIS_FL] = projection * (-x + y + r);
    out->speed_mps[CHASSIS_FR] = projection * ( x + y + r);
    out->speed_mps[CHASSIS_BR] = projection * ( x - y + r);
    out->speed_mps[CHASSIS_BL] = projection * (-x - y + r);
}

static void FixedForward(const Chassis_t *base, const ChassisWheels_t *in, ChassisTwist_t *v, float projection)
{
    const float *w = in->speed_mps;
    const float front = w[CHASSIS_FL] + w[CHASSIS_FR];
    const float rear = w[CHASSIS_BL] + w[CHASSIS_BR];
    const float factor = 0.25f / projection;
    v->vx_mps = (w[CHASSIS_FR] - w[CHASSIS_FL] + w[CHASSIS_BR] - w[CHASSIS_BL]) * factor;
    v->vy_mps = (front - rear) * factor;
    v->wz_radps = (front + rear) * factor / (base->geometry.half_length_m + base->geometry.half_width_m);
}

#endif
