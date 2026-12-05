#include "tcp_force6.h"

#include <string.h>

#include "position_tran.h"

/* 工作区放静态区，不占调用任务的栈，所以不可重入 */
static float s_frames[KIN_MAX_JOINTS][4][4];
static float s_jac[6][KIN_MAX_JOINTS];

static bool IsFinite(float x)
{
    return (x - x) == 0.0f;
}

TcpForceStatus_t TcpForce6_Solve(const TcpForceContext_t *ctx, const float *q_deg,
                                 const float wrench_tcp[TCP_FORCE_DIM], float tau_nm[6])
{
    float tcp_to_base[4][4];
    float f_base[3];
    float m_base[3];
    float lever[3];
    float shift[3];
    float p_end[3];
    float p_tcp[3];
    float w[6];
    float f_tcp[3];
    float m_tcp[3];

    if (tau_nm == NULL)
    {
        return TCP_FORCE_BAD_PARAM;
    }
    memset(tau_nm, 0, 6U * sizeof(float));
    if (ctx == NULL || ctx->dh == NULL || q_deg == NULL || wrench_tcp == NULL || ctx->joint_count != 6U)
    {
        return TCP_FORCE_BAD_PARAM;
    }
    for (unsigned int i = 0U; i < 6U; ++i)
    {
        if (!IsFinite(q_deg[i]) || !IsFinite(wrench_tcp[i]))
        {
            return TCP_FORCE_NOT_FINITE;
        }
    }

    DH_Frames(ctx->dh, q_deg, 6U, s_frames);
    DH_Jacobian((const float (*)[4][4])s_frames, 6U, s_jac);

    /* TCP -> 基座：frames[5] 是 DH 末端，再乘 end_to_tcp */
    if (ctx->end_to_tcp != NULL)
    {
        Trans4_Mul((const float (*)[4])s_frames[5], ctx->end_to_tcp, tcp_to_base);
    }
    else
    {
        memcpy(tcp_to_base, s_frames[5], sizeof(tcp_to_base));
    }

    /* 力和力矩只旋转不平移 */
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        f_tcp[i] = wrench_tcp[i];
        m_tcp[i] = wrench_tcp[3U + i];
    }
    Trans4_MulVec((const float (*)[4])tcp_to_base, f_tcp, f_base);
    Trans4_MulVec((const float (*)[4])tcp_to_base, m_tcp, m_base);

    /* 作用点从 TCP 平移到 DH 末端原点（雅克比的参考点）：M_end = M + (p_tcp - p_end) x F */
    Trans4_GetPos((const float (*)[4])tcp_to_base, p_tcp);
    Trans4_GetPos((const float (*)[4])s_frames[5], p_end);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        lever[i] = p_tcp[i] - p_end[i];
    }
    Vec3_Cross(lever, f_base, shift);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        w[i] = f_base[i];
        w[3U + i] = m_base[i] + shift[i];
    }

    /* tau = J^T * w */
    for (unsigned int j = 0U; j < 6U; ++j)
    {
        float sum = 0.0f;

        for (unsigned int r = 0U; r < 6U; ++r)
        {
            sum += s_jac[r][j] * w[r];
        }
        if (!IsFinite(sum))
        {
            memset(tau_nm, 0, 6U * sizeof(float));
            return TCP_FORCE_NOT_FINITE;
        }
        tau_nm[j] = sum;
    }
    return TCP_FORCE_OK;
}
