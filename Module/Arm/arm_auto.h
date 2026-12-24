#ifndef ARM_AUTO_H
#define ARM_AUTO_H

#include "arm.h"

/* ARM_AUTO1：反馈 TCP 三维直线拟合，增量推进 */
void Arm_UpdateAuto1Target(Arm_t *arm);
/* ARM_AUTO2：继承拟合 Z，正交化 X，绕 -Y 做固定半径圆周运动 */
void Arm_UpdateAuto2Target(Arm_t *arm);
/* ARM_AUTO3：绕 AUTO2 翻转后的 Z 做固定半径圆周运动 */
void Arm_UpdateAuto3Target(Arm_t *arm);

#endif
