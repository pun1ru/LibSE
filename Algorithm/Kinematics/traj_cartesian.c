#include "traj_cartesian.h"

#include <math.h>
#include <string.h>

#include "position_tran.h"

#define TRAJ_NLERP_SIN_EPS  1e-4f   /* sin(omega) 小于此值用 nlerp，避免除以接近 0 的数 */

static float Traj_Clamp01(float x)
{
    if (!(x > 0.0f)) { return 0.0f; }   /* 同时挡住 NaN */
    return x > 1.0f ? 1.0f : x;
}

static bool Traj_AllFinite(const float *v, unsigned int n)
{
    for (unsigned int i = 0U; i < n; ++i)
    {
        if (!isfinite(v[i])) { return false; }
    }
    return true;
}

/* 归一化，返回 false 表示零或非有限 */
static bool Traj_NormalizeQuat(const float in[4], float out[4])
{
    float n2 = 0.0f;

    if (!Traj_AllFinite(in, 4U)) { return false; }
    for (unsigned int i = 0U; i < 4U; ++i) { n2 += in[i] * in[i]; }
    if (!(n2 > 1e-12f)) { return false; }
    {
        const float inv = 1.0f / sqrtf(n2);

        for (unsigned int i = 0U; i < 4U; ++i) { out[i] = in[i] * inv; }
    }
    return true;
}

float TrajCart_TimeScale(TrajTimeLaw_t law, float t, float T, float *ds_dt)
{
    const bool valid = isfinite(T) && T > 0.0f;
    const float tau = valid ? Traj_Clamp01(t / T) : 1.0f;
    const bool inside = valid && (t > 0.0f) && (t < T);
    float s, ds = 0.0f;

    if (law == TRAJ_TIME_CUBIC)
    {
        s = tau * tau * (3.0f - 2.0f * tau);
        if (valid) { ds = 6.0f * tau * (1.0f - tau) / T; }
    }
    else
    {
        s = tau;
        if (valid) { ds = 1.0f / T; }
    }
    if (ds_dt != NULL) { *ds_dt = inside ? ds : 0.0f; }
    return s;
}

/* 已归一化、已同半球的 q0/q1 + 预计算量的 slerp */
static void Traj_SlerpPre(const float q0[4], const float q1[4], float omega, float inv_sin,
                          bool nlerp, float s, float out[4])
{
    float k0, k1;

    if (nlerp)
    {
        k0 = 1.0f - s;
        k1 = s;
    }
    else
    {
        k0 = sinf((1.0f - s) * omega) * inv_sin;
        k1 = sinf(s * omega) * inv_sin;
    }
    for (unsigned int i = 0U; i < 4U; ++i) { out[i] = k0 * q0[i] + k1 * q1[i]; }
    if (nlerp)
    {
        float n2 = 0.0f;

        for (unsigned int i = 0U; i < 4U; ++i) { n2 += out[i] * out[i]; }
        {
            const float inv = 1.0f / sqrtf(n2);   /* 同半球且夹角极小，n2 接近 1，不会为 0 */

            for (unsigned int i = 0U; i < 4U; ++i) { out[i] *= inv; }
        }
    }
}

/* 算同半球的 q1 和夹角量。q0、q1_in 已归一化 */
static void Traj_SlerpPrepare(const float q0[4], const float q1_in[4], float q1[4],
                              float *omega, float *inv_sin, bool *nlerp)
{
    float dot = 0.0f;

    for (unsigned int i = 0U; i < 4U; ++i) { dot += q0[i] * q1_in[i]; }
    {
        const float sign = dot < 0.0f ? -1.0f : 1.0f;   /* 双覆盖：取短弧 */

        for (unsigned int i = 0U; i < 4U; ++i) { q1[i] = sign * q1_in[i]; }
        dot *= sign;
    }
    if (dot > 1.0f) { dot = 1.0f; }
    *omega = acosf(dot);
    {
        const float sin_o = sinf(*omega);

        *nlerp = sin_o < TRAJ_NLERP_SIN_EPS;
        *inv_sin = *nlerp ? 0.0f : 1.0f / sin_o;
    }
}

void TrajCart_Slerp(const float q0_in[4], const float q1_in[4], float s, float out[4])
{
    float q0[4], q1n[4], q1[4];
    float omega, inv_sin;
    bool nlerp;

    if (!Traj_NormalizeQuat(q0_in, q0) || !Traj_NormalizeQuat(q1_in, q1n))
    {
        out[0] = 1.0f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
        return;
    }
    Traj_SlerpPrepare(q0, q1n, q1, &omega, &inv_sin, &nlerp);
    Traj_SlerpPre(q0, q1, omega, inv_sin, nlerp, Traj_Clamp01(s), out);
}

bool TrajCart_InitQuat(TrajCart_t *traj, const float p0[3], const float q0_in[4],
                       const float p1[3], const float q1_in[4],
                       float duration_s, TrajTimeLaw_t law)
{
    TrajCart_t tmp;
    float q1n[4];

    if (traj == NULL || p0 == NULL || p1 == NULL || q0_in == NULL || q1_in == NULL ||
        !isfinite(duration_s) || !(duration_s > 0.0f) ||
        !Traj_AllFinite(p0, 3U) || !Traj_AllFinite(p1, 3U) ||
        (law != TRAJ_TIME_LINEAR && law != TRAJ_TIME_CUBIC))
    {
        return false;
    }
    memset(&tmp, 0, sizeof(tmp));
    if (!Traj_NormalizeQuat(q0_in, tmp.q0) || !Traj_NormalizeQuat(q1_in, q1n))
    {
        return false;
    }
    for (unsigned int i = 0U; i < 3U; ++i)
    {
        tmp.p0[i] = p0[i];
        tmp.dp[i] = p1[i] - p0[i];
    }
    Traj_SlerpPrepare(tmp.q0, q1n, tmp.q1, &tmp.omega, &tmp.inv_sin_omega, &tmp.nlerp);
    tmp.duration_s = duration_s;
    tmp.law = law;
    *traj = tmp;
    return true;
}

bool TrajCart_Init(TrajCart_t *traj, const float T0[4][4], const float T1[4][4],
                   float duration_s, TrajTimeLaw_t law)
{
    float p0[3], p1[3], R0[3][3], R1[3][3], q0[4], q1[4];

    if (T0 == NULL || T1 == NULL) { return false; }
    Trans4_GetPos(T0, p0);
    Trans4_GetPos(T1, p1);
    Trans4_GetRotation(T0, R0);
    Trans4_GetRotation(T1, R1);
    Matrix_ToQuat((const float (*)[3])R0, q0);
    Matrix_ToQuat((const float (*)[3])R1, q1);
    return TrajCart_InitQuat(traj, p0, q0, p1, q1, duration_s, law);
}

void TrajCart_Eval(const TrajCart_t *traj, float t, float p[3], float q[4], float pose[4][4])
{
    const float s = TrajCart_TimeScale(traj->law, t, traj->duration_s, NULL);
    float pos[3], quat[4];

    for (unsigned int i = 0U; i < 3U; ++i) { pos[i] = traj->p0[i] + s * traj->dp[i]; }
    Traj_SlerpPre(traj->q0, traj->q1, traj->omega, traj->inv_sin_omega, traj->nlerp, s, quat);

    if (p != NULL) { memcpy(p, pos, sizeof(pos)); }
    if (q != NULL) { memcpy(q, quat, sizeof(quat)); }
    if (pose != NULL)
    {
        float R[3][3];

        Quat_ToMatrix(quat, R);
        for (unsigned int r = 0U; r < 3U; ++r)
        {
            for (unsigned int c = 0U; c < 3U; ++c) { pose[r][c] = R[r][c]; }
            pose[r][3] = pos[r];
            pose[3][r] = 0.0f;
        }
        pose[3][3] = 1.0f;
    }
}

uint32_t TrajCart_Sample(const TrajCart_t *traj, float dt, float (*poses)[4][4], uint32_t max_n)
{
    uint32_t n = 0U;
    float t = 0.0f;

    if (traj == NULL || poses == NULL || !isfinite(dt) || !(dt > 0.0f)) { return 0U; }
    while (n < max_n && t < traj->duration_s)
    {
        TrajCart_Eval(traj, t, NULL, NULL, poses[n]);
        ++n;
        t = (float)n * dt;   /* 乘法而不是累加，避免 float 累积误差 */
    }
    if (n < max_n)   /* 终点 */
    {
        TrajCart_Eval(traj, traj->duration_s, NULL, NULL, poses[n]);
        ++n;
    }
    return n;
}
