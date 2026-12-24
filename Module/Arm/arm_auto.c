#include "arm_auto.h"

#include <math.h>
#include <stdbool.h>

#include "algorism.h"
#include "arm_jointctrl.h"

/*--------------------------------------ARM_AUTO3：五维 DLS 绕杆圆周--------------------------------------*/
/* 任务：TCP 位置（3 维）+ 入口 TCP_Z 随圆周旋转的方向（2 维）。
 * J5 = [Jv_tcp; L*e1ᵀ Jw; L*e2ᵀ Jw]，dq = W⁻¹J5ᵀ(J5 W⁻¹ J5ᵀ + λ²I)⁻¹ e5。
 * 圆周角 phi 由 CH1 积分，位置目标 = 圆心 + Rot(axis, phi)(p0 - 圆心)。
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

/* 入口锁存圆心和初始半径向量。初始化失败时保持对齐的关节目标。 */
static void Arm_InitAuto23(Arm_t *arm, uint8_t which)
{
    ArmAutoCore_t *core = &arm->auto_core;
    ArmAuto3_t *st = which == 2U ? &arm->auto2 : &arm->auto3;
    const float (*t)[4] = (const float (*)[4])arm->observer.tcp_to_base;
    float x1[3];

    Arm_AlignJointTarget(arm);
    arm->host.ctrl_align_pending = 0U;
    st->align_pending = 0U;
    st->valid = 0U;
    if (which == 2U)
    {
        const ArmAuto2Param_t *p = &arm->config.param.auto2;
        core->frame_valid = 0U;
        if (!core->ready || !core->fit.valid) return;

        /* 保留拟合 Z；-Y = X_tcp × Z，X = Z × (-Y)。 */
        for (unsigned i = 0; i < 3; ++i) core->z_lock[i] = core->fit.z_est[i];
        Auto3_Cross(core->core_x, core->z_lock, st->axis);
        if (!(Auto3_Norm(st->axis) > 1e-3f) || !Auto1Fit_Unit(st->axis)) return;
        Auto3_Cross(core->z_lock, st->axis, core->x_lock);
        for (unsigned i = 0; i < 3; ++i)
            st->p0_rel[i] = -p->center_x_m * core->x_lock[i] - p->center_z_m * core->z_lock[i];
    }
    else
    {
        const float radius = arm->config.param.auto3.radius_m;
        if (!core->frame_valid || !(radius > 0.0f)) return;
        /* 每次均从 AUTO2 入口基重新旋转，重复进入不会叠加 phi2。 */
        Auto3_Rotate(arm->auto2.axis, core->phi2_rad, core->x_lock, x1);
        Auto3_Rotate(arm->auto2.axis, core->phi2_rad, core->z_lock, st->axis);
        for (unsigned i = 0; i < 3; ++i) st->p0_rel[i] = radius * x1[i];
    }
    const float r = Auto3_Norm(st->p0_rel);
    if (!isfinite(r) || r < 1e-6f) return;
    for (unsigned i = 0; i < 3; ++i)
    {
        st->center_m[i] = t[i][3] - st->p0_rel[i];
        if (!isfinite(st->center_m[i])) return;
        for (unsigned j = 0; j < 3; ++j)
        {
            if (!isfinite(t[i][j])) return;
            st->r0[i][j] = t[i][j];
        }
    }
    st->phi_rad = 0.0f;
    st->pos_err_m = 0.0f;
    st->rot_err_rad = 0.0f;
    st->valid = 1U;
    if (which == 2U) core->frame_valid = 1U;
}

static void Arm_UpdateAuto23Target(Arm_t *arm, uint8_t which)
{
    ArmAuto3_t *st = which == 2U ? &arm->auto2 : &arm->auto3;
    const float rate_dps = which == 2U ? arm->config.param.auto2.rate_dps : arm->config.param.auto3.rate_dps;
    const float max_pos_err_m = which == 2U ? arm->config.param.auto2.max_pos_err_m
                                            : arm->config.param.auto3.max_pos_err_m;
    const IkNumericParam_t *ikp = &arm->config.param.ik.numeric;
    const uint8_t n = arm->config.param.joint_count;
    const float cycle_s = arm->config.param.traj.cycle_s;
    float q[KIN_MAX_JOINTS];
    float frames[KIN_MAX_JOINTS][4][4];
    float jac[6][KIN_MAX_JOINTS];
    float row[5][KIN_MAX_JOINTS];
    float w_inv[KIN_MAX_JOINTS];
    float dq[KIN_MAX_JOINTS];
    float r_off[3], p_tcp[3], k[3], e_p[3], p_d[3], rel[3];
    float err[5], y[5], gram[5][5];
    float dphi, pos_norm, rot_norm, scale;
    const float (*end)[4];
    const float (*et)[4] = (const float (*)[4])arm->config.param.end_to_tcp;

    if (st->align_pending != 0U)
    {
        Arm_InitAuto23(arm, which);
        return;
    }
    if (st->valid == 0U || n < 5U || n > KIN_MAX_JOINTS)
    {
        return;
    }

    /* CH1 推进圆周角：AUTO2 只沿逆时针（phi 增大）单向推进；AUTO3 双方向。位置误差过大时只允许往回退 */
    dphi = Arm_RcAxis(arm->ik_rc.ch1) * rate_dps * ARM_AUTO3_DEG_TO_RAD * cycle_s;
    if (which == 2U && dphi < 0.0f)
    {
        dphi = 0.0f;
    }
    if (st->pos_err_m <= max_pos_err_m || fabsf(st->phi_rad + dphi) < fabsf(st->phi_rad))
    {
        st->phi_rad += dphi;
    }

    for (uint8_t i = 0U; i < n; ++i)
    {
        q[i] = arm->joint_ctrl[i].target_deg;
        w_inv[i] = 1.0f / fmaxf(arm->config.param.ik.weight[i], ikp->weight_floor);
    }
    DH_Frames(arm->config.param.dh, q, n, frames);
    DH_Jacobian((const float (*)[4][4])frames, n, jac);
    end = (const float (*)[4])frames[n - 1U];

    /* TCP 位姿：end * end_to_tcp；r_off = 末端原点指向 TCP 的向量（基座系） */
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        r_off[i] = end[i][0] * et[0][3] + end[i][1] * et[1][3] + end[i][2] * et[2][3];
        p_tcp[i] = end[i][3] + r_off[i];
    }

    Auto3_Rotate(st->axis, st->phi_rad, st->p0_rel, rel);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        p_d[i] = st->center_m[i] + rel[i];
        e_p[i] = p_d[i] - p_tcp[i];
    }
    /* 姿态任务：入口 TCP_Z 随圆周绕 axis 转到 z_d；e1、e2 = 绕 axis 转过的入口 TCP_X/Y，供误差投影用 */
    {
        float x0[3], y0[3], z0_e[3], z_cur[3], z_d[3];

        for (unsigned int i = 0U; i < 3U; ++i)
        {
            x0[i] = st->r0[i][0];
            y0[i] = st->r0[i][1];
            z0_e[i] = st->r0[i][2];
            z_cur[i] = end[i][0] * et[0][2] + end[i][1] * et[1][2] + end[i][2] * et[2][2];
        }
        Auto3_Rotate(st->axis, st->phi_rad, x0, st->e1);
        Auto3_Rotate(st->axis, st->phi_rad, y0, st->e2);
        Auto3_Rotate(st->axis, st->phi_rad, z0_e, z_d);
        Auto3_Cross(z_cur, z_d, k);
    }

    pos_norm = Auto3_Norm(e_p);
    rot_norm = Auto3_Norm(k);
    st->pos_err_m = pos_norm;
    st->rot_err_rad = rot_norm;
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
        row[3][i] = ikp->orientation_length_m * Auto3_Dot(st->e1, jw);
        row[4][i] = ikp->orientation_length_m * Auto3_Dot(st->e2, jw);
    }
    err[0] = e_p[0];
    err[1] = e_p[1];
    err[2] = e_p[2];
    err[3] = ikp->orientation_length_m * Auto3_Dot(st->e1, k);
    err[4] = ikp->orientation_length_m * Auto3_Dot(st->e2, k);

    for (unsigned int r = 0U; r < 5U; ++r)
    {
        for (unsigned int c = 0U; c < 5U; ++c)
        {
            float sum = r == c ? ikp->damping * ikp->damping : 0.0f;

            for (uint8_t i = 0U; i < n; ++i)
            {
                sum += w_inv[i] * row[r][i] * row[c][i];
            }
            gram[r][c] = sum;
        }
    }
    if (!Auto3_SolveSpd5((const float (*)[5])gram, err, y))
    {
        return;     /* 求解失败：保持上一周期目标 */
    }
    {
        float peak = 0.0f;
        const float step_rad = ikp->max_step_deg * ARM_AUTO3_DEG_TO_RAD;

        for (uint8_t i = 0U; i < n; ++i)
        {
            float s = 0.0f;

            for (unsigned int r = 0U; r < 5U; ++r)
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
    Arm_UpdateAuto23Target(arm, 2U);
}

void Arm_UpdateAuto3Target(Arm_t *arm)
{
    Arm_UpdateAuto23Target(arm, 3U);
}

/*--------------------------------------ARM_AUTO1：科技核心初始对准 + 直线探测--------------------------------------*/
/* 反馈 TCP 拟合三维方向，目标关节角仅用于五维 DLS 线性化。
 * core_x 固定为入口 TCP_Z，约束姿态但不约束平移方向。 */
static bool Auto1_ComputeZ0(const float core_x[3], float z0[3])
{
    const float gravity_axis[3] = {0.0f, 0.0f, -1.0f}; /* 基座系：重力轴，与 J0 的转轴（基座 +Z）反向 */
    const float d = Auto3_Dot(gravity_axis, core_x);
    float proj[3], nrm;

    for (unsigned int i = 0U; i < 3U; ++i)
    {
        proj[i] = gravity_axis[i] - d * core_x[i];
    }
    nrm = Auto3_Norm(proj);
    if (!(nrm > 1e-6f))
    {
        return false;   /* core_x 与重力轴几乎平行，平面退化，无法定义 z0 */
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        z0[i] = -proj[i] / nrm;    /* 与重力轴点乘为负 */
    }
    return true;
}

/* 任取一个与 axis 不平行的参考向量做 Gram-Schmidt，得到 axis 的固定正交基（供 5 维 DLS 的轴向对齐两行用） */
static void Auto1_ComputePerp(const float axis[3], float e1[3], float e2[3])
{
    static const float ref_a[3] = {1.0f, 0.0f, 0.0f};
    static const float ref_b[3] = {0.0f, 0.0f, 1.0f};
    const float *ref = fabsf(Auto3_Dot(axis, ref_a)) < 0.9f ? ref_a : ref_b;
    const float d = Auto3_Dot(ref, axis);
    float proj[3], nrm;

    for (unsigned int i = 0U; i < 3U; ++i)
    {
        proj[i] = ref[i] - d * axis[i];
    }
    nrm = Auto3_Norm(proj);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        e1[i] = nrm > 1e-6f ? proj[i] / nrm : 0.0f;
    }
    Auto3_Cross(axis, e1, e2);
}

/* 入口：对齐关节目标，锁存 core_x/e1/e2/z0/entry_pos，重置拟合器和指令行程（每次重新进入 AUTO1 都会调用） */
static void Arm_InitAuto1(Arm_t *arm)
{
    ArmAutoCore_t *core = &arm->auto_core;
    const float (*t)[4] = (const float (*)[4])arm->observer.tcp_to_base;

    Arm_AlignJointTarget(arm);
    arm->host.ctrl_align_pending = 0U;

    for (unsigned int i = 0U; i < 3U; ++i)
    {
        core->core_x[i] = t[i][2];          /* 入口 TCP_Z（基座系），锁存，全程不变 */
        core->entry_pos_m[i] = t[i][3];
    }
    core->ready = Auto1_ComputeZ0(core->core_x, core->z0) ? 1U : 0U;
    Auto1_ComputePerp(core->core_x, core->e1, core->e2);

    Auto1Fit_Init(&core->fit, core->z0);
    core->s_m = 0.0f;
    core->pos_err_m = 0.0f;
    core->align_pending = 0U;
}

void Arm_UpdateAuto1Target(Arm_t *arm)
{
    ArmAutoCore_t *core = &arm->auto_core;
    const ArmAuto1Param_t *p1 = &arm->config.param.auto1;
    const uint8_t n = arm->config.param.joint_count;
#if !ARM_AUTO1_GRAVITY_ONLY
    const IkNumericParam_t *ikp = &arm->config.param.ik.numeric;
    const float cycle_s = arm->config.param.traj.cycle_s;
    float q[KIN_MAX_JOINTS];
    float frames[KIN_MAX_JOINTS][4][4];
    float jac[6][KIN_MAX_JOINTS];
    float row[5][KIN_MAX_JOINTS];
    float w_inv[KIN_MAX_JOINTS];
    float dq[KIN_MAX_JOINTS];
    float r_off[3], p_tcp[3], a_cur[3], k[3], e_p[3], p_d[3];
    const float *z_hat = core->fit.z_cmd;
    float err[5], y[5], gram[5][5];
    float pos_norm, rot_norm, scale;
    bool ff_active = false;     /* 本周期 CH1 是否在推进，决定是否输出前馈力 */
    const float (*end)[4];
    const float (*et)[4] = (const float (*)[4])arm->config.param.end_to_tcp;

#endif
    if (core->align_pending != 0U)
    {
        Arm_InitAuto1(arm);
        Arm_ExtForceClear(arm);     /* 还没锁存好 core_z，先不出前馈力矩 */
        return;
    }
    if (core->ready == 0U || n < 5U || n > KIN_MAX_JOINTS)
    {
        Arm_ExtForceClear(arm);
        return;
    }

    float measured[3], tracking[3];
    for (unsigned i = 0; i < 3; ++i)
    {
        measured[i] = arm->observer.tcp_position_m[i] - core->entry_pos_m[i];
        tracking[i] = core->fit.offset_m[i] - measured[i];
    }
    core->pos_err_m = Auto3_Norm(tracking);
    if (!isfinite(core->pos_err_m))
    {
        Arm_ExtForceClear(arm);
        return;
    }
#if !ARM_AUTO1_GRAVITY_ONLY
    if (core->s_m > 0.0f)
#endif
    {
        Auto1Fit_Observe(&core->fit, measured, core->z0, p1->sample_step_m, p1->min_travel_m);
    }

#if ARM_AUTO1_GRAVITY_ONLY
    Arm_ExtForceClear(arm);
#else
    for (uint8_t i = 0U; i < n; ++i)
    {
        q[i] = arm->joint_ctrl[i].target_deg;
        w_inv[i] = 1.0f / fmaxf(arm->config.param.ik.weight[i], ikp->weight_floor);
    }
    DH_Frames(arm->config.param.dh, q, n, frames);
    DH_Jacobian((const float (*)[4][4])frames, n, jac);
    end = (const float (*)[4])frames[n - 1U];

    for (unsigned int i = 0U; i < 3U; ++i)
    {
        r_off[i] = end[i][0] * et[0][3] + end[i][1] * et[1][3] + end[i][2] * et[2][3];
        p_tcp[i] = end[i][3] + r_off[i];
        a_cur[i] = end[i][0] * et[0][2] + end[i][1] * et[1][2] + end[i][2] * et[2][2];   /* 当前 TCP_Z */
    }

    /* Gate only on the IK residual, not impedance tracking error. */
    for (unsigned i = 0; i < 3; ++i)
    {
        e_p[i] = core->entry_pos_m[i] + core->fit.offset_m[i] - p_tcp[i];
    }
    const float ik_error = Auto3_Norm(e_p);
    /* CH1 正向决定速度，CH0 只偏转方向。位置增量和前馈力共用平滑后的 z_cmd。 */
    const float ch1 = Arm_RcAxis(arm->ik_rc.ch1);
    const float ch0 = Arm_RcAxis(arm->ik_rc.ch0);
    const float push = ch1 * p1->rate_mps * cycle_s;
    if (ik_error <= p1->max_pos_err_m &&
        Auto1Fit_Advance(&core->fit, core->core_x, ch0, ch1, push, cycle_s))
    {
        core->s_m += push;
        ff_active = true;
    }

    /* 前馈力：沿 z_hat 正方向 ARM_AUTO1_FF_FORCE_N（写 wrench 的 Fx Fy Fz）。wrench 是 TCP 系，所以把基座系的 z_hat 转到 TCP 系（R^T * z_hat）。
     * 本周期写入，下个周期的 Arm_ExtForceUpdate 映射成关节力矩（Arm_Run 里 ExtForceUpdate 在 UpdateTarget 之前） */
    {
        const float (*tb)[4] = (const float (*)[4])arm->observer.tcp_to_base;
        float wrench[TCP_FORCE_DIM] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        const float ff_n = p1->ff_force_n > 0.0f ? p1->ff_force_n : ARM_AUTO1_FF_FORCE_N;

        /* 只在 CH1 正在推进（和上面 s_m 积分同条件）时出力，回中或位置误差超限暂停时撤掉 */
        if (ff_active)
        {
            for (unsigned int j = 0U; j < 3U; ++j)
            {
                wrench[j] = ff_n * (tb[0][j] * z_hat[0] + tb[1][j] * z_hat[1] + tb[2][j] * z_hat[2]);
            }
        }
        (void)Arm_SetTcpWrench(arm, wrench);
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        p_d[i] = core->entry_pos_m[i] + core->fit.offset_m[i];
        e_p[i] = p_d[i] - p_tcp[i];
    }
    Auto3_Cross(a_cur, core->core_x, k);     /* TCP_Z 对齐 core_x 的误差（小角近似） */

    pos_norm = Auto3_Norm(e_p);
    rot_norm = Auto3_Norm(k);
    if (!isfinite(pos_norm) || !isfinite(rot_norm))
    {
        Arm_ExtForceClear(arm);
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

    /* 五维雅可比与误差：Jv_tcp = Jv + Jw × r_off；轴向对齐两行乘 L，量纲与位置一致 */
    for (uint8_t i = 0U; i < n; ++i)
    {
        const float jw[3] = {jac[3][i], jac[4][i], jac[5][i]};
        float jw_x_r[3];

        Auto3_Cross(jw, r_off, jw_x_r);
        row[0][i] = jac[0][i] + jw_x_r[0];
        row[1][i] = jac[1][i] + jw_x_r[1];
        row[2][i] = jac[2][i] + jw_x_r[2];
        row[3][i] = ikp->orientation_length_m * Auto3_Dot(core->e1, jw);
        row[4][i] = ikp->orientation_length_m * Auto3_Dot(core->e2, jw);
    }
    err[0] = e_p[0];
    err[1] = e_p[1];
    err[2] = e_p[2];
    err[3] = ikp->orientation_length_m * Auto3_Dot(core->e1, k);
    err[4] = ikp->orientation_length_m * Auto3_Dot(core->e2, k);

    for (unsigned int r = 0U; r < 5U; ++r)
    {
        for (unsigned int c = 0U; c < 5U; ++c)
        {
            float sum = r == c ? ikp->damping * ikp->damping : 0.0f;

            for (uint8_t i = 0U; i < n; ++i)
            {
                sum += w_inv[i] * row[r][i] * row[c][i];
            }
            gram[r][c] = sum;
        }
    }
    if (!Auto3_SolveSpd5((const float (*)[5])gram, err, y))
    {
        Arm_ExtForceClear(arm);
        return;     /* 求解失败：保持上一周期目标 */
    }
    {
        float peak = 0.0f;
        const float step_rad = ikp->max_step_deg * ARM_AUTO3_DEG_TO_RAD;

        for (uint8_t i = 0U; i < n; ++i)
        {
            float s = 0.0f;

            for (unsigned int r = 0U; r < 5U; ++r)
            {
                s += row[r][i] * y[r];
            }
            dq[i] = w_inv[i] * s;
            peak = fmaxf(peak, fabsf(dq[i]));
        }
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
#endif
}
