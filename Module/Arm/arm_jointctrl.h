#ifndef ARM_JOINTCTRL_H
#define ARM_JOINTCTRL_H

/* 使能许可只在退出保护时检查。还须通过参数、反馈和限位检查。 */
#define ARM_YAW_ENABLE_ALLOWED    0U

/* 无机械支撑时，普通保护只冻结已运行的抬升轴。断电、故障和急停需独立防坠。 */
#define ARM_WAIST_DISABLE_ALLOWED 0U

#include "arm.h"

/*--------------------------------------控制--------------------------------------*/
/* 进使能态的第一次控制前调用：目标取当前多圈关节角，同时清 PID 和输出 */
void Arm_AlignJointTarget(Arm_t *arm);
/* 进 HOST 的第一次控制前调用：锁存当前圈限位，目标对齐当前观测，PID 清零，默认不开闭环 */
void Arm_AlignHostTarget(Arm_t *arm);
/* 非使能态每周期调用：目标跟随当前多圈关节角 */
void Arm_TrackJointTarget(Arm_t *arm);
/* 按当前状态选择目标来源：ENABLE 跟踪当前观测，HOST 使用上位机目标，其他状态跟踪当前观测
 * ENABLE/HOST 的首次进入对齐、PID 清零也在这里处理 */
void Arm_UpdateTarget(Arm_t *arm);
/* 统一关节控制：内部按状态选择闭环关节，不再区分普通控制和 HOST 控制
 * ENABLE 全部关节闭环，HOST 由 host.host_closed_loop_mask 决定，其他状态发零指令
 * 限位在上一层的目标更新里处理；误差不做最短路径折叠，控制输出写进各电机并发送 */
void Arm_JointControl(Arm_t *arm);

/* ArmTask 每周期调用一次，含保护态。 */
void Arm_AuxControl(Arm_t *arm);
/* 仅在 ArmTask 内调用。单位 rad，超限、未运行或保护态返回 false，保留原目标。 */
bool Arm_SetWaistTargetRad(Arm_t *arm, float rad);
bool Arm_SetYawTargetRad(Arm_t *arm, float rad);

/* 遥控器通道归一化到 [-1, 1]，带死区；AUTO 模块也用它 */
float Arm_RcAxis(int16_t channel);

/*--------------------------------------通信--------------------------------------*/
/* 每个电机发一帧各自控制模式下的零指令；位置轴只请求 0x92，不发送 0x81
 * 经 sendcommand 逐个发：J0、J2 在不同的 RM 电机组（不同发送帧），不会重复发同一帧 */
void Arm_SendZeroCommand(Arm_t *arm);
/* 把 joint_ctrl 里的输出按各电机控制模式写成指令并发送，先全部写完再统一发 */
void Arm_SendJointCommand(Arm_t *arm);
/* 给每个提供使能操作的电机发一帧使能，RM 电机没有使能帧，跳过 */
void Arm_SendEnableCommand(Arm_t *arm);
/* 给每个提供失能操作的电机发一帧失能，没有失能实现的电机跳过 */
void Arm_SendDisableCommand(Arm_t *arm);

#endif
