#include "dh.h"

#include <math.h>
#include <string.h>

#include "position_tran.h"

#define DH_DEG_TO_RAD (3.141592653589793f / 180.0f)
//根据构建的dh参数构建变换矩阵
void DH_Transform(const DH_Param_t *param, float q_deg, float T[4][4])
{
    float theta = (q_deg + param->theta_offset_deg) * DH_DEG_TO_RAD;
    float alpha = param->alpha_deg * DH_DEG_TO_RAD;
    float ct = cosf(theta), st = sinf(theta);
    float ca = cosf(alpha), sa = sinf(alpha);

    T[0][0] = ct;      T[0][1] = -st;      T[0][2] = 0.0f; T[0][3] = param->a_m;
    T[1][0] = st * ca; T[1][1] = ct * ca;  T[1][2] = -sa;  T[1][3] = -sa * param->d_m;
    T[2][0] = st * sa; T[2][1] = ct * sa;  T[2][2] = ca;   T[2][3] = ca * param->d_m;
    T[3][0] = 0.0f;    T[3][1] = 0.0f;     T[3][2] = 0.0f; T[3][3] = 1.0f;
}
//根据dh参数表返回对应的变换矩阵数组，输出相邻坐标系的变换矩阵组成的数组
void DH_LinkTransforms(const DH_Param_t *table, const float *q_deg, uint8_t n, float (*T)[4][4])
{
    for (uint8_t k = 0U; k < n; ++k)
    {
        DH_Transform(&table[k], q_deg[k], T[k]);
    }
}
//正向运动学，输出基座到末端的变换矩阵
void DH_ForwardKinematics(const DH_Param_t *table, const float *q_deg,
                          uint8_t n, float T[4][4])
{
    float joint[4][4];
    float result[4][4];

    Trans4_Identity(T);

    for (uint8_t k = 0U; k < n; ++k)
    {
        DH_Transform(&table[k], q_deg[k], joint);
        Trans4_Mul(T, joint, result);
        memcpy(T, result, sizeof(result));
    }
}

//逐关节累乘，frames[k] = T_{0,k+1}
void DH_Frames(const DH_Param_t *table, const float *q_deg, uint8_t n, float (*frames)[4][4])
{
    float link[4][4];

    for (unsigned int k = 0U; k < n; ++k)
    {
        DH_Transform(&table[k], q_deg[k], link);
        if (k == 0U)
        {
            memcpy(frames[0], link, sizeof(link));
        }
        else
        {
            Trans4_Mul(frames[k - 1U], link, frames[k]);   /* 输出与输入不别名 */
        }
    }
}

//几何雅可比：线速度行 z × r，角速度行 z
void DH_Jacobian(const float (*frames)[4][4], uint8_t n, float jac[6][KIN_MAX_JOINTS])
{
    const float (*tool)[4] = frames[n - 1U];

    for (unsigned int i = 0U; i < n; ++i)
    {
        const float (*f)[4] = frames[i];
        const float z[3] = {f[0][2], f[1][2], f[2][2]};
        const float r[3] = {tool[0][3] - f[0][3],
                            tool[1][3] - f[1][3],
                            tool[2][3] - f[2][3]};

        jac[0][i] = z[1] * r[2] - z[2] * r[1];
        jac[1][i] = z[2] * r[0] - z[0] * r[2];
        jac[2][i] = z[0] * r[1] - z[1] * r[0];
        jac[3][i] = z[0];
        jac[4][i] = z[1];
        jac[5][i] = z[2];
    }
}
