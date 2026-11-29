#ifndef DH_H
#define DH_H

#include <stdint.h>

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

#endif
