#ifndef STATION_KINEMATICS_H
#define STATION_KINEMATICS_H

#include "station.h"

/* 电机反馈 -> 关节角/角速度；方向使用 LKMotor 的 inverse 配置。 */
void Station_UpdateObservation(Station_t *station);

/* DH 正运动学，再与 end_to_tcp 相乘得到 TCP 位姿。 */
void Station_ForwardKinematics(Station_t *station);

#endif
