#include "swerve.h"
#include <math.h>

static const float x_sign[] = {1, 1, -1, -1};
static const float y_sign[] = {1, -1, -1, 1};

/* 轮心速度 = 平移速度 + 角速度叉乘轮心位置；零速时舵角由执行层保持。 */
static void Inverse(const Chassis_t *base, const ChassisTwist_t *v, ChassisWheels_t *out)
{
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
        const float vx = v->vx_mps - v->wz_radps * y_sign[i] * base->geometry.half_width_m;
        const float vy = v->vy_mps + v->wz_radps * x_sign[i] * base->geometry.half_length_m;
        out->speed_mps[i] = sqrtf(vx * vx + vy * vy);
        if (out->speed_mps[i] > 0) out->angle_rad[i] = atan2f(vy, vx);
    }
}

static void Forward(const Chassis_t *base, const ChassisWheels_t *in, ChassisTwist_t *v)
{
    const float length = base->geometry.half_length_m, width = base->geometry.half_width_m;
    float sum_x = 0, sum_y = 0, moment = 0;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
        const float vx = in->speed_mps[i] * cosf(in->angle_rad[i]);
        const float vy = in->speed_mps[i] * sinf(in->angle_rad[i]);
        sum_x += vx;
        sum_y += vy;
        moment += length * x_sign[i] * vy - width * y_sign[i] * vx;
    }
    v->vx_mps = sum_x / CHASSIS_WHEEL_COUNT;
    v->vy_mps = sum_y / CHASSIS_WHEEL_COUNT;
    v->wz_radps = moment / (CHASSIS_WHEEL_COUNT * (length * length + width * width));
}

bool Swerve_Init(Swerve_t *chassis, ChassisGeometry_t geometry)
{
    static const ChassisOps_t ops = {.inverse = Inverse, .forward = Forward};
    return chassis && Chassis_BaseInit(&chassis->base, CHASSIS_SWERVE, geometry, &ops);
}
