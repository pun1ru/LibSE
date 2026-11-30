#ifndef TRAJ_JOINT_H
#define TRAJ_JOINT_H

#include <stdbool.h>
#include <stdint.h>

#include "kin_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 关节空间三次多项式插值。单位 deg、deg/s、deg/s^2。
 * q(t) = a0 + a1 t + a2 t^2 + a3 t^3，t ∈ [0, T]
 * 四个边界条件正好是：起止位置 q0、qf，起止速度 v0、vf。
 *   a0 = q0
 *   a1 = v0
 *   a2 = (3h − (2 v0 + vf) T) / T^2
 *   a3 = (−2h + (v0 + vf) T) / T^3,   h = qf − q0
 * 起止加速度不受控（由上面四个条件决定），不为 0。
 * 不使用动态内存。t 超出 [0, T] 时钳到端点。 */

typedef struct {
    float a[4];         /* 系数 a0..a3 */
    float duration_s;   /* T */
} TrajCubic_t;

typedef struct {
    TrajCubic_t joint[KIN_MAX_JOINTS];
    uint8_t n;
    float duration_s;
} TrajJoint_t;

/* 单关节。T 必须为正且有限，其余必须有限，否则返回 false 且不改 traj */
bool TrajCubic_Init(TrajCubic_t *traj, float q0_deg, float qf_deg, float v0_dps, float vf_dps, float duration_s);
/* pos/vel/acc 任一可为 NULL */
void TrajCubic_Eval(const TrajCubic_t *traj, float t_s, float *pos_deg, float *vel_dps, float *acc_dps2);

/* n 个关节共用同一个时长 T。KIN_MIN_JOINTS <= n <= KIN_MAX_JOINTS。任一关节参数非法则整体拒绝，traj 不变 */
bool TrajJoint_Init(TrajJoint_t *traj, uint8_t n, const float *q0_deg, const float *qf_deg,
                    const float *v0_dps, const float *vf_dps, float duration_s);
/* q/dq/ddq 任一可为 NULL，长度 n */
void TrajJoint_Eval(const TrajJoint_t *traj, float t_s, float *q_deg, float *dq_dps, float *ddq_dps2);

#ifdef __cplusplus
}
#endif

#endif
