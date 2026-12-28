#ifndef ARM_KINEMATICS_H
#define ARM_KINEMATICS_H

#include "arm.h"

/* 零点标定：把当前姿态记为机械零位，各电机的 zero_point 取当前原始编码器值
 * 任一关节还没收到反馈则不修改任何关节并返回 false；标定值只在 RAM 里，要保留需抄回 module_init 的配置 */
bool Arm_CalibrateZero(Arm_t *arm);
/* 电机反馈 -> 关节角，方向按 ArmParam_t.direction 折算（+1 正向转编码器增大，-1 减小） */
void Arm_UpdateJointAngle(Arm_t *arm);
/* 关节目标 -> 电机目标，Arm_UpdateJointAngle 的反向（差速腕：电机 J5 = 关节 J5 - 关节 J4） */
void Arm_JointTargetToMotor(Arm_t *arm);
/* 腰电机 DH 前置变换（q 取腰观测角）；未收到腰反馈时用 0 */
void Arm_WaistTransform(const Arm_t *arm, float T[4][4]);
/* 腰前置变换 * 7 轴 DH 正运动学，输出末端到基座变换 */
void Arm_ForwardKinematicsJoints(const Arm_t *arm, const float *q_deg, float T[4][4]);
/* 腰前置变换 * 7 轴逐关节 DH 坐标系（frames[k] = 基座到第 k 个末端坐标系） */
void Arm_DhFrames(const Arm_t *arm, const float *q_deg, float (*frames)[4][4]);
/* 关节角 -> 末端到基座的齐次变换，DH 正运动学 */
void Arm_ForwardKinematics(Arm_t *arm);
/* DH 末端/TCP 到基座的变换 -> 三维坐标与欧拉角 */
void Arm_ExtractPose(Arm_t *arm);
/* DH 末端位姿 -> TCP 位姿（Arm_TcpTargetToEnd 的反向）。 */
void Arm_EndPoseToTcp(const Arm_t *arm, const float end_pose[4][4], float tcp_pose[4][4]);
/* 将基座系下的 TCP 目标位姿换算为 DH 末端目标位姿，供现有数值 IK 使用。 */
void Arm_TcpTargetToEnd(const Arm_t *arm, const float tcp_target[4][4], float end_target[4][4]);
/* 将 IK 内部保存的 DH 末端目标换算回 TCP 位姿并提取位置/欧拉角。 */
bool Arm_GetIkTargetTcpPose(const Arm_t *arm, float position_m[3], float euler_deg[3]);

#endif
