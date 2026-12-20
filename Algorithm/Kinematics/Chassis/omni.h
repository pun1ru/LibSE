#ifndef LIBSE_OMNI_H
#define LIBSE_OMNI_H
#include "chassis_kinematics.h"

typedef struct { Chassis_t base; } Omni_t;
bool Omni_Init(Omni_t *chassis, ChassisGeometry_t geometry);
#endif
