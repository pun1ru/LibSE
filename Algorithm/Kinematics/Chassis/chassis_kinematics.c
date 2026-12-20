#include "chassis_kinematics.h"
#include <math.h>

bool Chassis_BaseInit(Chassis_t *base, ChassisType_t type, ChassisGeometry_t g, const ChassisOps_t *ops)
{
    if (!base || !ops || !ops->inverse || !ops->forward || !(g.half_length_m > 0 && g.half_width_m > 0)
        || !isfinite(g.half_length_m + g.half_width_m)) return false;
    *base = (Chassis_t){type, g, ops};
    return true;
}

void Chassis_Inverse(const Chassis_t *base, const ChassisTwist_t *body, ChassisWheels_t *wheels)
{
    *wheels = (ChassisWheels_t){0};
    base->ops->inverse(base, body, wheels);
}

void Chassis_Forward(const Chassis_t *base, const ChassisWheels_t *wheels, ChassisTwist_t *body)
{
    base->ops->forward(base, wheels, body);
}
