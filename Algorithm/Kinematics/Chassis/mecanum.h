#ifndef LIBSE_MECANUM_H
#define LIBSE_MECANUM_H
#include "chassis_kinematics.h"

typedef struct { Chassis_t base; } Mecanum_t;
bool Mecanum_Init(Mecanum_t *chassis, ChassisGeometry_t geometry);
#endif
