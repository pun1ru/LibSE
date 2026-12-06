#ifndef ARM_AUTO_H
#define ARM_AUTO_H

#include "arm.h"

/* ARM_AUTO1：科技核心初始对准 + 沿科技核心 z 轴直线探测，更新 core_x/z0/theta 的 EKF 估计；每周期调用，更新关节目标 */
void Arm_UpdateAuto1Target(Arm_t *arm);
/* ARM_AUTO2：圆心在进入时 TCP 系 XZ 平面内，绕进入时 TCP_X 转；每周期调用，更新关节目标 */
void Arm_UpdateAuto2Target(Arm_t *arm);
/* ARM_AUTO3：绕杆轴圆周（转轴为最近一次进入 AUTO2 时的 TCP -Z）；每周期调用，更新关节目标 */
void Arm_UpdateAuto3Target(Arm_t *arm);

#endif
