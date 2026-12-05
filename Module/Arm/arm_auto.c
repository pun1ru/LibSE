#include "arm_auto.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "algorism.h"
#include "arm_ik.h"
#include "arm_jointctrl.h"
#include "arm_kinematics.h"
#include "position_tran.h"

/*--------------------------------------ARM_AUTO3：五维 DLS 绕杆圆周--------------------------------------*/
/* 任务：TCP 位置（3 维）+ 杆轴方向 a = -TCP_Z 保持 a_d（2 维），绕杆轴的姿态角不跟踪。
 * J5 = [Jv_tcp; L*e1ᵀ Jw; L*e2ᵀ Jw]，dq = W⁻¹J5ᵀ(J5 W⁻¹ J5ᵀ + λ²I)⁻¹ e5。
 * 圆周角 phi 由 CH1 积分，位置目标 = 圆心 + Rot(a_d, phi)(p0 - 圆心)。
 * 线性化点取上一周期的关节目标（与数值 IK 一致）。 */
#define ARM_AUTO3_DEG_TO_RAD    0.017453292519943295f
#define ARM_AUTO3_RAD_TO_DEG    57.29577951308232f

static void Auto3_Cross(const float a[3], const float b[3], float c[3])
{
    c[0] = a[1] * b[2] - a[2] * b[1];
    c[1] = a[2] * b[0] - a[0] * b[2];
    c[2] = a[0] * b[1] - a[1] * b[0];
}

static float Auto3_Dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static float Auto3_Norm(const float a[3])
{
    return sqrtf(Auto3_Dot(a, a));
}

/* 5x5 对称正定 Cholesky 求解 a·x = b；主元非正返回 false */
static bool Auto3_SolveSpd5(const float a[5][5], const float b[5], float x[5])
{
    float l[5][5] = {{0.0f}};
    float y[5];

    for (unsigned int i = 0U; i < 5U; ++i)
    {
        for (unsigned int j = 0U; j <= i; ++j)
        {
            float s = a[i][j];

            for (unsigned int k = 0U; k < j; ++k)
            {
                s -= l[i][k] * l[j][k];
            }
            if (i == j)
            {
                if (!(s > 1e-12f))
                {
                    return false;
                }
                l[i][i] = sqrtf(s);
            }
            else
            {
                l[i][j] = s / l[j][j];
            }
        }
    }
    for (unsigned int i = 0U; i < 5U; ++i)
    {
        float s = b[i];

        for (unsigned int k = 0U; k < i; ++k)
        {
            s -= l[i][k] * y[k];
        }
        y[i] = s / l[i][i];
    }
    for (int i = 4; i >= 0; --i)
    {
        float s = y[i];

        for (unsigned int k = (unsigned int)i + 1U; k < 5U; ++k)
        {
            s -= l[k][i] * x[k];
        }
        x[i] = s / l[i][i];
    }
    return true;
}

/* Rodrigues：v 绕单位轴 a 转 phi */
static void Auto3_Rotate(const float a[3], float phi, const float v[3], float out[3])
{
    const float c = cosf(phi);
    const float s = sinf(phi);
    const float d = Auto3_Dot(a, v) * (1.0f - c);
    float axv[3];

    Auto3_Cross(a, v, axv);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        out[i] = v[i] * c + axv[i] * s + a[i] * d;
    }
}

/* 6x6 对称正定 Cholesky 求解；AUTO3 的第 6 行是零行 + 阻尼，解的第 6 分量为 0，等价于 5 维 */
static bool Auto3_SolveSpd6(const float a[6][6], const float b[6], float x[6])
{
    float l[6][6] = {{0.0f}};
    float y[6];

    for (unsigned int i = 0U; i < 6U; ++i)
    {
        for (unsigned int j = 0U; j <= i; ++j)
        {
            float s = a[i][j];

            for (unsigned int k = 0U; k < j; ++k)
            {
                s -= l[i][k] * l[j][k];
            }
            if (i == j)
            {
                if (!(s > 1e-12f))
                {
                    return false;
                }
                l[i][i] = sqrtf(s);
            }
            else
            {
                l[i][j] = s / l[j][j];
            }
        }
    }
    for (unsigned int i = 0U; i < 6U; ++i)
    {
        float s = b[i];

        for (unsigned int k = 0U; k < i; ++k)
        {
            s -= l[i][k] * y[k];
        }
        y[i] = s / l[i][i];
    }
    for (int i = 5; i >= 0; --i)
    {
        float s = y[i];

        for (unsigned int k = (unsigned int)i + 1U; k < 6U; ++k)
        {
            s -= l[k][i] * x[k];
        }
        x[i] = s / l[i][i];
    }
    return true;
}

/* 进入 AUTO2 / AUTO3：对齐观测，锁存转轴 / 圆心 / 起点 */
/* which = 2：AUTO2；其余：AUTO3。锁存转轴 / 圆心 / 起点，AUTO2 同时刷新 AUTO3 用的 rod_axis */
static void Arm_InitAutoCircle(Arm_t *arm, uint8_t which)
{
    ArmAuto3_t *au = which == 2U ? &arm->auto2 : &arm->auto3;
    const ArmAuto3Param_t *p = &arm->config.param.auto3;
    const ArmAuto2Param_t *p2 = &arm->config.param.auto2;
    const float (*t)[4] = (const float (*)[4])arm->observer.tcp_to_base;

    Arm_AlignJointTarget(arm);
    arm->host.ctrl_align_pending = 0U;
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        /* AUTO2 转轴 = 进入时 TCP_X；AUTO3 转轴 = 最近一次进入 AUTO2 时的 TCP -Z（没进过则退回 TCP_X），都锁存 */
        au->axis[i] = which == 2U ? t[i][0] : (arm->rod_axis_valid != 0U ? arm->rod_axis[i] : t[i][0]);
        au->e1[i] = 0.0f;       /* 循环后按转轴重新构造 */
        /* 圆心在进入时 TCP 的 +Z 方向 radius 处（axis_side = -1 则在 -Z 侧），p0_rel = TCP - 圆心 */
        au->p0_rel[i] = which == 2U ? (-p2->center_x_m * t[i][0] - p2->center_z_m * t[i][2])   /* TCP - 圆心，圆心在进入时 TCP 的 XZ 平面内 */
                                    : (p->radius_m * p->axis_side * t[i][2]);
        au->center[i] = t[i][3] - au->p0_rel[i];
    }
    {
        /* e1：TCP_X / TCP_Y 里与转轴夹角更大的那个，去掉沿转轴的分量后归一化 */
        float c0[3], c1[3], nrm;
        const float *h;

        for (unsigned int i = 0U; i < 3U; ++i)
        {
            c0[i] = t[i][0];
            c1[i] = t[i][1];
        }
        /* 先取与转轴夹角更大的那个：AUTO2 转轴是 TCP_X 时选 TCP_Y */
        h = fabsf(Auto3_Dot(c0, au->axis)) < fabsf(Auto3_Dot(c1, au->axis)) ? c0 : c1;
        {
            const float d = Auto3_Dot(h, au->axis);

            for (unsigned int i = 0U; i < 3U; ++i)
            {
                au->e1[i] = h[i] - d * au->axis[i];
            }
        }
        nrm = Auto3_Norm(au->e1);
        if (nrm > 1e-6f)
        {
            for (unsigned int i = 0U; i < 3U; ++i)
            {
                au->e1[i] /= nrm;
            }
        }
    }
    Auto3_Cross(au->axis, au->e1, au->e2);
    /* 转轴在进入时 TCP 系下的表示 b = Rᵀ a：之后约束 R_tcp * b 保持等于 a */
    for (unsigned int j = 0U; j < 3U; ++j)
    {
        au->body_axis[j] = t[0][j] * au->axis[0] + t[1][j] * au->axis[1] + t[2][j] * au->axis[2];
    }
    if (which == 2U)
    {
        for (unsigned int i = 0U; i < 3U; ++i)
        {
            arm->rod_axis[i] = -t[i][2];    /* 每次进入 AUTO2 刷新 AUTO3 的转轴 */
        }
        arm->rod_axis_valid = 1U;
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        for (unsigned int j = 0U; j < 3U; ++j)
        {
            au->r0[i][j] = t[i][j];
        }
    }
    au->phi_rad = 0.0f;
    au->pos_err_m = 0.0f;
    au->rot_err_rad = 0.0f;
    au->valid = 1U;
    au->align_pending = 0U;
}

static void Arm_UpdateAutoCircle(Arm_t *arm, uint8_t which)
{
    ArmAuto3_t *au = which == 2U ? &arm->auto2 : &arm->auto3;
    const float rate_dps = which == 2U ? arm->config.param.auto2.rate_dps : arm->config.param.auto3.rate_dps;
    const float max_pos_err_m = which == 2U ? arm->config.param.auto2.max_pos_err_m
                                            : arm->config.param.auto3.max_pos_err_m;
    const IkNumericParam_t *ikp = &arm->config.param.ik.numeric;
    const uint8_t n = arm->config.param.joint_count;
    const float cycle_s = arm->config.param.traj.cycle_s;
    float q[KIN_MAX_JOINTS];
    float frames[KIN_MAX_JOINTS][4][4];
    float jac[6][KIN_MAX_JOINTS];
    float row[6][KIN_MAX_JOINTS];
    float w_inv[KIN_MAX_JOINTS];
    float dq[KIN_MAX_JOINTS];
    float r_off[3], p_tcp[3], a_cur[3], k[3], e_p[3], p_d[3], rel[3];
    float err[6], y[6], gram[6][6];
    float dphi, pos_norm, rot_norm, scale;
    const float (*end)[4];
    const float (*et)[4] = (const float (*)[4])arm->config.param.end_to_tcp;

    if (au->align_pending != 0U)
    {
        Arm_InitAutoCircle(arm, which);
        return;
    }
    if (au->valid == 0U || n < 5U || n > KIN_MAX_JOINTS)
    {
        return;
    }

    /* CH1 推进圆周角：位置误差过大时只允许往回退，避免目标跑到机构够不到的地方后越积越远 */
    dphi = Arm_RcAxis(arm->ik_rc.ch1) * rate_dps * ARM_AUTO3_DEG_TO_RAD * cycle_s;
    if (au->pos_err_m <= max_pos_err_m || fabsf(au->phi_rad + dphi) < fabsf(au->phi_rad))
    {
        au->phi_rad += dphi;
    }

    for (uint8_t i = 0U; i < n; ++i)
    {
        q[i] = arm->joint_ctrl[i].target_deg;
        w_inv[i] = 1.0f / fmaxf(arm->config.param.ik.weight[i], ikp->weight_floor);
    }
    DH_Frames(arm->config.param.dh, q, n, frames);
    DH_Jacobian((const float (*)[4][4])frames, n, jac);
    end = (const float (*)[4])frames[n - 1U];
    float vb[3];    /* end_to_tcp 旋转 * 转轴的 TCP 系表示 */
    for (unsigned int j = 0U; j < 3U; ++j)
    {
        vb[j] = et[j][0] * au->body_axis[0] + et[j][1] * au->body_axis[1] + et[j][2] * au->body_axis[2];
    }

    /* TCP 位姿：end * end_to_tcp；r_off = 末端原点指向 TCP 的向量（基座系） */
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        r_off[i] = end[i][0] * et[0][3] + end[i][1] * et[1][3] + end[i][2] * et[2][3];
        p_tcp[i] = end[i][3] + r_off[i];
        a_cur[i] = end[i][0] * vb[0] + end[i][1] * vb[1] + end[i][2] * vb[2];   /* 当前 TCP_X */
    }

    /* 目标位置：圆心 + Rot(a_d, phi)(p0 - 圆心)；方向误差 k = a_cur × a_d（小角度近似，不含绕杆轴分量） */
    Auto3_Rotate(au->axis, au->phi_rad, au->p0_rel, rel);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        p_d[i] = au->center[i] + rel[i];
        e_p[i] = p_d[i] - p_tcp[i];
    }
    if (which == 2U)
    {
        /* AUTO2：完整姿态误差 0.5 * Σ c_k × d_k，d = Rot(axis, phi) * r0，让 TCP 姿态随圆周绕转轴转 */
        k[0] = 0.0f;
        k[1] = 0.0f;
        k[2] = 0.0f;
        for (unsigned int col = 0U; col < 3U; ++col)
        {
            float c[3], d0[3], d[3], cx[3];

            for (unsigned int i = 0U; i < 3U; ++i)
            {
                c[i] = end[i][0] * et[0][col] + end[i][1] * et[1][col] + end[i][2] * et[2][col];
                d0[i] = au->r0[i][col];
            }
            Auto3_Rotate(au->axis, au->phi_rad, d0, d);
            Auto3_Cross(c, d, cx);
            for (unsigned int i = 0U; i < 3U; ++i)
            {
                k[i] += 0.5f * cx[i];
            }
        }
    }
    else
    {
        Auto3_Cross(a_cur, au->axis, k);
    }
    {
        /* 五维姿态任务：TCP_Z 方向跟随圆周，z_d = Rot(axis, phi) * z0；绕 TCP 自身 Z 的自旋是冗余自由度，不约束。
         * e1、e2 = Rot(axis, phi) * (进入时 TCP_X, TCP_Y)，都垂直于 z_d，随 phi 连续变化 */
        float x0[3], y0[3], z0[3], z_cur[3], z_d[3];

        for (unsigned int i = 0U; i < 3U; ++i)
        {
            x0[i] = au->r0[i][0];
            y0[i] = au->r0[i][1];
            z0[i] = au->r0[i][2];
            z_cur[i] = end[i][0] * et[0][2] + end[i][1] * et[1][2] + end[i][2] * et[2][2];
        }
        Auto3_Rotate(au->axis, au->phi_rad, x0, au->e1);
        Auto3_Rotate(au->axis, au->phi_rad, y0, au->e2);
        Auto3_Rotate(au->axis, au->phi_rad, z0, z_d);
        Auto3_Cross(z_cur, z_d, k);
    }
    pos_norm = Auto3_Norm(e_p);
    rot_norm = Auto3_Norm(k);
    au->pos_err_m = pos_norm;
    au->rot_err_rad = rot_norm;
    if (!isfinite(pos_norm) || !isfinite(rot_norm))
    {
        return;
    }
    scale = pos_norm > ikp->max_pos_err_m ? ikp->max_pos_err_m / pos_norm : 1.0f;
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        e_p[i] *= scale;
    }
    scale = rot_norm > ikp->max_rot_err_rad ? ikp->max_rot_err_rad / rot_norm : 1.0f;
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        k[i] *= scale;
    }

    /* 五维雅可比与误差：Jv_tcp = Jv + Jw × r_off；姿态两行乘 L，量纲与位置一致 */
    for (uint8_t i = 0U; i < n; ++i)
    {
        const float jw[3] = {jac[3][i], jac[4][i], jac[5][i]};
        float jw_x_r[3];

        Auto3_Cross(jw, r_off, jw_x_r);
        row[0][i] = jac[0][i] + jw_x_r[0];
        row[1][i] = jac[1][i] + jw_x_r[1];
        row[2][i] = jac[2][i] + jw_x_r[2];
        row[3][i] = ikp->orientation_length_m * Auto3_Dot(au->e1, jw);
        row[4][i] = ikp->orientation_length_m * Auto3_Dot(au->e2, jw);
        /* 第 6 行：绕转轴的转角，只有 AUTO2 约束 */
        row[5][i] = 0.0f;   /* 绕 TCP 自身 Z 的自旋是冗余自由度，两个状态都不约束 */
    }
    err[0] = e_p[0];
    err[1] = e_p[1];
    err[2] = e_p[2];
    err[3] = ikp->orientation_length_m * Auto3_Dot(au->e1, k);
    err[4] = ikp->orientation_length_m * Auto3_Dot(au->e2, k);
    err[5] = 0.0f;

    for (unsigned int r = 0U; r < 6U; ++r)
    {
        for (unsigned int c = 0U; c < 6U; ++c)
        {
            float sum = r == c ? ikp->damping * ikp->damping : 0.0f;

            for (uint8_t i = 0U; i < n; ++i)
            {
                sum += w_inv[i] * row[r][i] * row[c][i];
            }
            gram[r][c] = sum;
        }
    }
    if (!Auto3_SolveSpd6((const float (*)[6])gram, err, y))
    {
        return;     /* 求解失败：保持上一周期目标 */
    }
    {
        float peak = 0.0f;
        const float step_rad = ikp->max_step_deg * ARM_AUTO3_DEG_TO_RAD;

        for (uint8_t i = 0U; i < n; ++i)
        {
            float s = 0.0f;

            for (unsigned int r = 0U; r < 6U; ++r)
            {
                s += row[r][i] * y[r];
            }
            dq[i] = w_inv[i] * s;
            peak = fmaxf(peak, fabsf(dq[i]));
        }
        /* 整体等比缩放保持方向，不逐关节截断 */
        scale = peak > step_rad ? step_rad / peak : 1.0f;
        for (uint8_t i = 0U; i < n; ++i)
        {
            ArmJointCtrl_t *ctrl = &arm->joint_ctrl[i];
            const float lead = ikp->max_lead_deg;
            const float observed = arm->observer.joint_deg[i];
            float next = q[i] + dq[i] * scale * ARM_AUTO3_RAD_TO_DEG;

            next = DoubleEdgeLimiter(next, observed - lead, observed + lead);
            next = DoubleEdgeLimiter(next, ctrl->limit_min_deg, ctrl->limit_max_deg);
            ctrl->target_deg = next;
        }
    }
}

void Arm_UpdateAuto2Target(Arm_t *arm)
{
    Arm_UpdateAutoCircle(arm, 2U);
}

void Arm_UpdateAuto3Target(Arm_t *arm)
{
    Arm_UpdateAutoCircle(arm, 3U);
}
