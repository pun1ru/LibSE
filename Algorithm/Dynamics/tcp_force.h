#ifndef TCP_FORCE_H
#define TCP_FORCE_H

#include <stdbool.h>
#include <stdint.h>

#include "dh.h"
#include "kin_config.h"

/* TCP 力 -> 关节力矩（静力映射 tau = J^T * w），纯算法层，不依赖 Arm_t / 电机 / FreeRTOS。
 * 结构仿照 ik_analytic：本文件放共用类型和按关节数分发的入口，tcp_force6.h / tcp_force7.h 放各自构型的实现。
 * 分文件的头会 include 本文件，所以本文件不能反向 include 它们，需要它们的地方（tcp_force.c）自己 include。
 *
 * 约定：
 *   - wrench_tcp = [Fx Fy Fz Mx My Mz]，表示在 TCP 坐标系下，N / N*m，作用点是 TCP 原点；
 *     含义是“TCP 要对外界施加的力”，不是外界作用在 TCP 上的力（两者差一个负号）
 *   - 输出 tau 是关节要输出的力矩 N*m，口径与 ArmDynamics_GravityModel 一致（关节空间、已按 direction 折算的关节角）
 *   - 雅克比是 DH_Jacobian 的几何雅克比，参考点是 DH 末端原点；TCP 与 DH 末端有偏置时，
 *     这里会把力矩从 TCP 平移到 DH 末端原点再乘 J^T，调用方不用自己折算 */

#define TCP_FORCE_DIM   6U      /* 力 3 + 力矩 3 */

typedef enum {
    TCP_FORCE_OK = 0,
    TCP_FORCE_BAD_PARAM,        /* 指针为空 / 关节数不在支持范围内 */
    TCP_FORCE_UNSUPPORTED,      /* 该关节数的映射还没实现（七轴） */
    TCP_FORCE_NOT_FINITE        /* 关节角、力或结果里有 NaN / Inf */
} TcpForceStatus_t;

typedef struct {
    const DH_Param_t *dh;               /* DH 表（改进 DH），joint_count 行 */
    uint8_t joint_count;                /* 6 或 7 */
    const float (*end_to_tcp)[4];       /* DH 末端 -> TCP 的 4x4 变换；NULL 表示 TCP 与 DH 末端重合 */
} TcpForceContext_t;

#ifdef __cplusplus
extern "C" {
#endif

/* 通用入口：按 ctx->joint_count 分发到六轴 / 七轴。
 * q_deg 为 joint_count 个关节角（deg，与 DH 表同口径）；tau_nm 为 joint_count 个输出。
 * 失败时 tau_nm 的 joint_count 项全部清零，返回非 OK。
 * 内部工作区是各分文件里的 static 缓冲区，不可重入：只能在同一个任务里调用 */
TcpForceStatus_t TcpForce_ToJointTorque(const TcpForceContext_t *ctx, const float *q_deg,
                                        const float wrench_tcp[TCP_FORCE_DIM], float *tau_nm);

/* 差速腕力矩换算：关节空间 -> 电机空间，原地修改 tau_nm（n 个）。
 * 差速腕下 q_yaw = m_pitch + m_yaw（见 Arm_UpdateJointAngle），由虚功相等得到：
 *   tau_m_pitch = tau_pitch + tau_yaw     （pitch 电机同时承担两个关节）
 *   tau_m_yaw   = tau_yaw                 （yaw 电机只承担 yaw 关节，不变）
 * use_differential 为 false、指针为空、下标越界或相同时什么都不做，所以调用方可以不加判断直接传参数。
 * pitch / yaw 为关节下标（0 基），七轴臂的腕关节同样按下标传入 */
void TcpForce_DiffTorque(float *tau_nm, uint8_t n, bool use_differential, uint8_t pitch, uint8_t yaw);

#ifdef __cplusplus
}
#endif

#endif
