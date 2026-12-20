#ifndef LIBSE_FIXED_WHEEL_H
#define LIBSE_FIXED_WHEEL_H
#include "chassis_kinematics.h"

/* 固定 45° 布局共用符号矩阵，麦轮和全向轮的速度投影不同。 */
static void FixedInverse(const Chassis_t *base, const ChassisTwist_t *v, ChassisWheels_t *out, float projection, float left_axis)
{
    const float x = v->vx_mps, y = v->vy_mps;
    const float r = (base->geometry.half_length_m + base->geometry.half_width_m) * v->wz_radps;
    out->speed_mps[CHASSIS_FL] = left_axis * projection * (x - y - r);
    out->speed_mps[CHASSIS_FR] = projection * (x + y + r);
    out->speed_mps[CHASSIS_BR] = projection * (x - y + r);
    out->speed_mps[CHASSIS_BL] = left_axis * projection * (x + y - r);
}

static void FixedForward(const Chassis_t *base, const ChassisWheels_t *in, ChassisTwist_t *v, float projection, float left_axis)
{
    const float *w = in->speed_mps;
    const float fl = left_axis * w[CHASSIS_FL], fr = w[CHASSIS_FR];
    const float bl = left_axis * w[CHASSIS_BL], br = w[CHASSIS_BR];
    const float factor = 0.25f / projection;
    v->vx_mps = (fl + fr + br + bl) * factor;
    v->vy_mps = (-fl + fr - br + bl) * factor;
    v->wz_radps = (-fl + fr + br - bl) * factor / (base->geometry.half_length_m + base->geometry.half_width_m);
}

#endif
