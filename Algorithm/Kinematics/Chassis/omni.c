#include "omni.h"
#include "fixed_wheel.h"

/* 四全向轮，滚动方向相对车头固定为 ±45° 或 ±135°，保留原左轮轴向约定。 */
static const float projection = 0.7071067812f;
static void Inverse(const Chassis_t *base, const ChassisTwist_t *v, ChassisWheels_t *out)
{
    FixedInverse(base, v, out, projection, -1.0f);
}

static void Forward(const Chassis_t *base, const ChassisWheels_t *in, ChassisTwist_t *v)
{
    FixedForward(base, in, v, projection, -1.0f);
}

bool Omni_Init(Omni_t *chassis, ChassisGeometry_t geometry)
{
    static const ChassisOps_t ops = {.inverse = Inverse, .forward = Forward};
    return chassis && Chassis_BaseInit(&chassis->base, CHASSIS_OMNI, geometry, &ops);
}
