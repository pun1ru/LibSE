#ifndef DH_H
#define DH_H

#include <stdint.h>

#include "kin_config.h"

//改进dh参数
typedef struct {
    float alpha_deg;        ///< αi-1：绕 x_{i-1} 旋转
    float a_m;              ///< ai-1：沿 x_{i-1} 平移
    float d_m;              ///< di：沿 z_i 平移
    float theta_offset_deg; ///< θi 的零位偏置，实际 θi = q_i + theta_offset
} DH_Param_t;
void DH_Transform(const DH_Param_t *param, float q_deg, float T[4][4]);
void DH_LinkTransforms(const DH_Param_t *table, const float *q_deg, uint8_t n, float (*T)[4][4]);
void DH_ForwardKinematics(const DH_Param_t *table, const float *q_deg,
                          uint8_t n, float T[4][4]);

/* 逐关节累乘的正运动学：frames[k] = T_{0,k+1}（基座到坐标系 k+1），最后一个是末端 */
void DH_Frames(const DH_Param_t *table, const float *q_deg, uint8_t n, float (*frames)[4][4]);

/* 几何 Jacobian（行 0..2 线速度、3..5 角速度，基座系），第 i 列对应第 i 个关节。
 * frames 为 DH_Frames 的输出。改进 DH 下第 i 个关节绕坐标系 i+1 的 z 轴转，轴线过该坐标系原点；仅适用转动关节。
 * 要求 1 <= n <= KIN_MAX_JOINTS，由调用方保证 */
void DH_Jacobian(const float (*frames)[4][4], uint8_t n, float jac[6][KIN_MAX_JOINTS]);

#endif
