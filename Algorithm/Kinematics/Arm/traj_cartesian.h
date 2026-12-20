#ifndef TRAJ_CARTESIAN_H
#define TRAJ_CARTESIAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 笛卡尔空间位姿插值：位置沿直线线性插值 p = p0 + s·(p1 − p0)，姿态 slerp，
 * 二者由同一个时间参数 s(t) ∈ [0,1] 驱动，所以位置和姿态同时出发、同时到达。
 * 四元数顺序 [w, x, y, z]，与 position_tran.h 一致。位置单位 m。不使用动态内存。 */

typedef enum {
    TRAJ_TIME_LINEAR = 0,   /* s = t/T，匀速，端点速度不连续 */
    TRAJ_TIME_CUBIC         /* s = 3τ² − 2τ³，τ = t/T，端点速度为 0（端点加速度不为 0） */
} TrajTimeLaw_t;

typedef struct {
    float p0[3];
    float dp[3];            /* p1 − p0 */
    float q0[4];
    float q1[4];            /* 已取到与 q0 同半球（dot ≥ 0） */
    float omega;            /* q0、q1 夹角（四元数空间），∈ [0, π/2] */
    float inv_sin_omega;    /* 1/sin(omega)，nlerp 时无效 */
    bool  nlerp;            /* 夹角过小，退化为归一化线性插值 */
    float duration_s;
    TrajTimeLaw_t law;
} TrajCart_t;

/* 时间参数：返回 s ∈ [0,1]。t 超界时钳制。ds_dt 可为 NULL（单位 1/s，区间外为 0） */
float TrajCart_TimeScale(TrajTimeLaw_t law, float t_s, float duration_s, float *ds_dt);

/* 四元数 slerp（独立可用）。q0、q1 不必同半球（内部取短弧），s 钳到 [0,1]，输出已归一化。
 * 输入为零或非有限时输出单位四元数 */
void TrajCart_Slerp(const float q0[4], const float q1[4], float s, float out[4]);

/* 用位置 + 四元数建轨迹。四元数会被归一化；零四元数、非有限值、T ≤ 0 返回 false 且不改 traj */
bool TrajCart_InitQuat(TrajCart_t *traj, const float p0[3], const float q0[4],
                       const float p1[3], const float q1[4],
                       float duration_s, TrajTimeLaw_t law);

/* 用 4×4 齐次变换建轨迹（姿态取左上 3×3，经 Matrix_ToQuat 转换） */
bool TrajCart_Init(TrajCart_t *traj, const float T0[4][4], const float T1[4][4],
                   float duration_s, TrajTimeLaw_t law);

/* 核心函数：时间 t 处的插值位姿。p、q、pose 任一可为 NULL；t 超界时钳制 */
void TrajCart_Eval(const TrajCart_t *traj, float t_s, float p[3], float q[4], float pose[4][4]);

/* 按固定步长 dt 采样整段轨迹，t = 0, dt, 2dt, … 最后补终点 t = T。最多写 max_n 个位姿，返回实际个数 */
uint32_t TrajCart_Sample(const TrajCart_t *traj, float dt_s, float (*poses)[4][4], uint32_t max_n);

#ifdef __cplusplus
}
#endif

#endif
