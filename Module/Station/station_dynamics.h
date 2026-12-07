#ifndef STATION_DYNAMICS_H
#define STATION_DYNAMICS_H

#include "station.h"

/* 按 Arm 的重力回归模型计算 dU/dq，并生成各关节重力前馈。 */
void Station_GravityUpdate(Station_t *station);
void Station_GravityClear(Station_t *station);

#endif
