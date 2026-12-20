#include "mecanum.h"
#include "fixed_wheel.h"

/* X 型麦轮，四轮向前均为正，实际电机安装方向由 inverse 处理。 */
static const float projection = 1.0f;
static void Inverse(const Chassis_t *base, const ChassisTwist_t *v, ChassisWheels_t *out)
{
    FixedInverse(base, v, out, projection, 1.0f);
}

static void Forward(const Chassis_t *base, const ChassisWheels_t *in, ChassisTwist_t *v)
{
    FixedForward(base, in, v, projection, 1.0f);
}

bool Mecanum_Init(Mecanum_t *chassis, ChassisGeometry_t geometry)
{
    static const ChassisOps_t ops = {.inverse = Inverse, .forward = Forward};
    return chassis && Chassis_BaseInit(&chassis->base, CHASSIS_MECANUM, geometry, &ops);
}
