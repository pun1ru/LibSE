#include "arm_auto.h"

#include <math.h>
#include <stdbool.h>

#include "algorism.h"
#include "arm_jointctrl.h"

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

/* 进入 AUTO2 / AUTO3：对齐观测，锁存转轴 / p0_rel（见本节顶部设计说明） */
/* which = 2：AUTO2（core_y 转轴，O(r) 含 center_z_m 偏移，CH1 单方向）；
 * 3：AUTO3（core_z_lock 转轴，O(r) 无 z 偏移，CH1 双方向）。
 * p0_rel 在本状态各自入口锁存一次（= 入口实际 TCP 位置 - O(r_entry)），之后只旋转这个固定向量，
 * 圆心 O(r) 随 r 的在线估计逐周期重新计算，两者结合保证状态切换时目标位置连续、不跳变。 */
static void Arm_InitAuto23(Arm_t *arm, uint8_t which)
{
    ArmAutoCore_t *core = &arm->auto_core;
    const ArmAuto1Param_t *p1 = &arm->config.param.auto1;
    ArmAuto3_t *st = which == 2U ? &arm->auto2 : &arm->auto3;
    const float (*t)[4] = (const float (*)[4])arm->observer.tcp_to_base;
    const float k0 = p1->origin_offset_m + arm->config.param.auto2.center_x_m;   /* 原点偏移 + O 点在核心系 x（负值） */
    const float *cx = which == 2U ? core->core_x : core->core_x1;   /* AUTO3 用转过后的 x1 */
    const float *cz = which == 2U ? core->z_lock : core->z1;
    float o_r[3];

    Arm_AlignJointTarget(arm);
    arm->host.ctrl_align_pending = 0U;

    if (which == 2U)
    {
        /* 首次进入 AUTO2：用 AUTO1 最终 theta 锁存 core_z，并据此算出 core_y，供 AUTO3 续用 */
        Auto3_Rotate(core->core_x, core->theta_rad, core->z0, core->z_lock);
        Auto3_Cross(core->z_lock, core->core_x, core->core_y);
        for (unsigned int i = 0U; i < 3U; ++i)
        {
            st->axis[i] = -core->core_y[i];    /* AUTO2 转轴取 -core_y（方向与原先相反） */
        }
    }
    else
    {
        /* 科技核心与 TCP 刚连：AUTO2 绕 axis2 转了 phi2，core_x、core_z 随之转到 x1、z1（core_y 即转轴，不变）。
         * 每次都从 AUTO1 锁存值重新算，重复进入不累积旋转；AUTO3 圆心沿 -x1，转轴 = z1 */
        const float phi2 = core->phi2_rad;      /* 离开 AUTO2 时锁存的最终 phi */

        Auto3_Rotate(arm->auto2.axis, phi2, core->core_x, core->core_x1);
        Auto3_Rotate(arm->auto2.axis, phi2, core->z_lock, core->z1);
        for (unsigned int i = 0U; i < 3U; ++i)
        {
            st->axis[i] = core->z1[i];
        }
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        st->base_pos_m[i] = t[i][3];            /* 科技核心随 TCP 一起动：基准点取进入本状态时的 TCP 位置 */
        o_r[i] = st->base_pos_m[i] + (k0 - core->r_m) * cx[i] +
                (which == 2U ? arm->config.param.auto2.center_z_m * cz[i] : 0.0f);
        st->p0_rel[i] = t[i][3] - o_r[i];       /* 入口实际 TCP 位置相对 O(r_entry) 的固定向量，之后不再变 */
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        for (unsigned int j = 0U; j < 3U; ++j)
        {
            st->r0[i][j] = t[i][j];     /* 入口 TCP 姿态（列 = 入口 TCP_X/Y/Z，世界系），姿态任务每周期据此旋转 */
        }
    }
    st->phi_rad = 0.0f;
    st->pos_err_m = 0.0f;
    st->rot_err_rad = 0.0f;
    st->valid = 1U;
    st->align_pending = 0U;
}

/* 注：旧版本这里曾按 which==2/3 分两支算姿态误差 k，但紧接着的无条件代码块会用 z_d 对齐重新覆盖 k，
 * 旧分支从未真正生效——AUTO2、AUTO3 实际跑的姿态任务一直是同一套（入口 TCP_Z 绕 axis 转到 z_d，2 维对齐，
 * 绕 axis 自转自由）。这里直接按这套统一逻辑实现，不再保留那个死分支。 */
static void Arm_UpdateAuto23Target(Arm_t *arm, uint8_t which)
{
    ArmAuto3_t *st = which == 2U ? &arm->auto2 : &arm->auto3;
    ArmAutoCore_t *core = &arm->auto_core;
    const ArmAuto1Param_t *p1 = &arm->config.param.auto1;
    const float rate_dps = which == 2U ? arm->config.param.auto2.rate_dps : arm->config.param.auto3.rate_dps;
    const float max_pos_err_m = which == 2U ? arm->config.param.auto2.max_pos_err_m
                                            : arm->config.param.auto3.max_pos_err_m;
    const IkNumericParam_t *ikp = &arm->config.param.ik.numeric;
    const uint8_t n = arm->config.param.joint_count;
    const float cycle_s = arm->config.param.traj.cycle_s;
    const float k0 = p1->origin_offset_m + arm->config.param.auto2.center_x_m;   /* 原点偏移 + O 点在核心系 x（负值） */
    const float *cx = which == 2U ? core->core_x : core->core_x1;   /* AUTO3 用转过后的 x1 */
    const float *cz = which == 2U ? core->z_lock : core->z1;
    float q[KIN_MAX_JOINTS];
    float frames[KIN_MAX_JOINTS][4][4];
    float jac[6][KIN_MAX_JOINTS];
    float row[5][KIN_MAX_JOINTS];
    float w_inv[KIN_MAX_JOINTS];
    float dq[KIN_MAX_JOINTS];
    float r_off[3], p_tcp[3], k[3], e_p[3], p_d[3], rel[3], o_r[3];
    float err[5], y[5], gram[5][5];
    float dphi, pos_norm, rot_norm, scale, r_obs_diff;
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

    /* 圆心 O(r) 随 r 的在线估计逐周期重算；目标位置 = O(r) + Rot(axis, phi) * p0_rel（入口锁存，不变） */
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        o_r[i] = st->base_pos_m[i] + (k0 - core->r_m) * cx[i] +
                (which == 2U ? arm->config.param.auto2.center_z_m * cz[i] : 0.0f);
    }
    Auto3_Rotate(st->axis, st->phi_rad, st->p0_rel, rel);
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        p_d[i] = o_r[i] + rel[i];
        e_p[i] = p_d[i] - p_tcp[i];
    }
    /* r 的观测差值在误差截幅前取：r_obs = r_current + 0.5 * (p_d - p_tcp)·core_x（精确线性，见文件顶部设计说明） */
    r_obs_diff = Auto3_Dot(e_p, cx);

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
        return;     /* 求解失败：保持上一周期目标，r 滤波也跳过本周期 */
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

    /* r 的标量 KF：AUTO2/AUTO3 共用同一条估计，每周期持续融合，不设位移门限 */
    if (p1->r_fixed == 0U)
    {
        const float r_obs = core->r_m + r_obs_diff;     /* O(r) 对 r 的系数是 -1，故观测差值系数为 1 */
        float kk;

        core->p_r += p1->r_q;
        kk = core->p_r / (core->p_r + p1->r_r0);
        core->r_m += kk * (r_obs - core->r_m);
        core->p_r *= (1.0f - kk);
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
/* 设计说明：
 * core_x 入口锁存 = 当时 TCP_Z，全程不变；z0 为入口在“重力轴（基座系 -Z，与 J0 转轴反向；J0 的 DH 参数
 * a=d=alpha=0，即 J0 绕基座 +Z 转）与 core_x”所在平面内、垂直 core_x 且与重力轴点乘为负的方向；x、z0 组成初始姿态。
 * 此后唯一未知量是 core_z 相对 z0 绕 core_x 转过的角度 theta：
 *   观测方程 z_obs(theta) = Rot(core_x, theta) * z0 对 theta 是非线性的（含 sin/cos）；
 *   但对已知的 z_obs 做 atan2 精确反解可以直接得到 theta_obs，使 "theta_obs = theta + noise" 对 theta 线性，
 *   等价于在这个特定几何下直接写出了 EKF 的线性化观测，用标量 KF 更新即可，不必再构造四元数的雅可比。
 * 约束：TCP_Z 与 core_x 保持共轴（2 维，绕 core_x 自转是冗余自由度，不约束）+ TCP 位置（3 维）= 5 维 DLS，
 * 复用上面已有的 Auto3_SolveSpd5。CH1 只能沿 core_z 正方向推进（物理上只有一个方向），位置误差过大时暂停。 */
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

static float Auto1_WrapPi(float a)
{
    const float pi = 3.14159265358979323846f;

    while (a > pi)
    {
        a -= 2.0f * pi;
    }
    while (a < -pi)
    {
        a += 2.0f * pi;
    }
    return a;
}

/* 入口：对齐关节目标，锁存 core_x/e1/e2/z0/entry_pos，重置 theta/r/s（每次重新进入 AUTO1 都会调用） */
static void Arm_InitAuto1(Arm_t *arm)
{
    ArmAutoCore_t *core = &arm->auto_core;
    const ArmAuto1Param_t *p1 = &arm->config.param.auto1;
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

    core->theta_rad = 0.0f;
    core->p_theta = p1->theta_q;
    core->r_m = p1->r0_m;
    core->p_r = p1->r_p0;   /* AUTO1 内不更新 r，先验方差写入，供 AUTO2/AUTO3 接续融合 */
    core->s_m = 0.0f;
    core->pos_err_m = 0.0f;
    core->align_pending = 0U;
}

void Arm_UpdateAuto1Target(Arm_t *arm)
{
    ArmAutoCore_t *core = &arm->auto_core;
    const ArmAuto1Param_t *p1 = &arm->config.param.auto1;
    const IkNumericParam_t *ikp = &arm->config.param.ik.numeric;
    const uint8_t n = arm->config.param.joint_count;
    const float cycle_s = arm->config.param.traj.cycle_s;
    float q[KIN_MAX_JOINTS];
    float frames[KIN_MAX_JOINTS][4][4];
    float jac[6][KIN_MAX_JOINTS];
    float row[5][KIN_MAX_JOINTS];
    float w_inv[KIN_MAX_JOINTS];
    float dq[KIN_MAX_JOINTS];
    float r_off[3], p_tcp[3], a_cur[3], k[3], e_p[3], p_d[3], z_hat[3];
    float err[5], y[5], gram[5][5];
    float pos_norm, rot_norm, scale;
    bool ff_active = false;     /* 本周期 CH1 是否在推进，决定是否输出前馈力 */
    const float (*end)[4];
    const float (*et)[4] = (const float (*)[4])arm->config.param.end_to_tcp;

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

    /* CH1：只沿 core_z 正方向推进（物理上只有一个方向能动），位置误差过大时暂停，不具备后退能力 */
    {
        const float push = Arm_RcAxis(arm->ik_rc.ch1) * p1->rate_mps * cycle_s;

        if (push > 0.0f && core->pos_err_m <= p1->max_pos_err_m)
        {
            core->s_m += push;
            ff_active = true;
        }
    }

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

    Auto3_Rotate(core->core_x, core->theta_rad, core->z0, z_hat);   /* core_z 当前估计 */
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
        p_d[i] = core->entry_pos_m[i] + core->s_m * z_hat[i];
        e_p[i] = p_d[i] - p_tcp[i];
    }
    Auto3_Cross(a_cur, core->core_x, k);     /* TCP_Z 对齐 core_x 的误差（小角近似） */

    pos_norm = Auto3_Norm(e_p);
    rot_norm = Auto3_Norm(k);
    core->pos_err_m = pos_norm;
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

    /* 角度 EKF：预测（随机游走，方差每周期累加）+ 观测更新（位移足够大时才用方向观测修正 theta） */
    {
        float d[3];
        float travel;

        for (unsigned int i = 0U; i < 3U; ++i)
        {
            d[i] = p_tcp[i] - core->entry_pos_m[i];
        }
        travel = Auto3_Norm(d);
        core->p_theta += p1->theta_q;
        if (travel > p1->min_travel_m)
        {
            float z0_perp[3], c1, c2, theta_obs, innov, kk;

            Auto3_Cross(core->core_x, core->z0, z0_perp);
            for (unsigned int i = 0U; i < 3U; ++i)
            {
                d[i] /= travel;
            }
            c1 = Auto3_Dot(d, core->z0);
            c2 = Auto3_Dot(d, z0_perp);
            theta_obs = atan2f(c2, c1);
            innov = Auto1_WrapPi(theta_obs - core->theta_rad);
            kk = core->p_theta / (core->p_theta + p1->theta_r0);
            core->theta_rad = Auto1_WrapPi(core->theta_rad + kk * innov);
            core->p_theta *= (1.0f - kk);
        }
    }
}
