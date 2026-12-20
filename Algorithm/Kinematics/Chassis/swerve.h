#ifndef LIBSE_SWERVE_H
#define LIBSE_SWERVE_H
#include "chassis_kinematics.h"

typedef struct { Chassis_t base; } Swerve_t;
bool Swerve_Init(Swerve_t *chassis, ChassisGeometry_t geometry);
#endif
