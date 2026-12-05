#include "ik_analytic6.h"

#include <math.h>
#include <string.h>

/* 六轴球腕 PUMA 型解析逆解（改进 DH，腕心解耦）。
 *
 * 支持的 DH 表（theta_offset 任意，a2 / a3 / d4 为非零自由量）：
 *   J0: alpha=  0, a=0 , d=0      J3: alpha=-90, a=a3, d=d4
 *   J1: alpha=-90, a=0 , d=0      J4: alpha= 90, a=0 , d=0
 *   J2: alpha=  0, a=a2, d=0      J5: alpha=-90, a=0 , d=0
 * 坐标系 4、5、6 原点重合（腕心），满足 Pieper 条件，所以 target 的位置就是腕心。
 *
 * 推导（下面 t1..t6 是 theta = q + offset）：
 *   1) 腕心在坐标系 1 里为 (X, 0, Z)，令 W = -Z、l = hypot(a3, d4)、psi = atan2(d4, a3)、d = t3 + psi：
 *        X = a2*cos(t2) + l*cos(t2 + d)
 *        W = a2*sin(t2) + l*sin(t2 + d)
 *      基座系 p = Rz(t1)*(X, 0, Z)：t1 = atan2(py, px) 时 X = +r，t1 = atan2(-py, -px) 时 X = -r。
 *   2) cos(d) = (X^2 + W^2 - a2^2 - l^2) / (2*a2*l)，d = +-acos；t2 = atan2(W, X) - atan2(l*sin d, a2 + l*cos d)。
 *   3) R3' = Rz(t1)*Rx(-90)*Rz(t2+t3)*Rx(-90)，M = R3'^T * R_target = Rz(t4)*Ry(-t5)*Rz(t6)，按 ZYZ 分解。
 *
 * 分支编号：bit0 肩（0 前 X>=0 / 1 后 X<0）、bit1 肘（0 为 d>=0 / 1 为 d<0）、bit2 腕（0 为 sin(t5)<=0 / 1 为 sin(t5)>0）。
 * target 是坐标系 6 在基座系下的位姿（不含 TCP），平移单位 m，不处理关节限位。
 * 腕奇异（sin(t5)≈0）时 t4 取 0，其余转角全部给 t6。肩奇异（腕心距 J0 轴线 <= 阈值）时 J0 保持传入的当前角。 */

#define A6_PI               3.14159265358979323846f
#define A6_TWO_PI           (2.0f * A6_PI)
#define A6_DEG_TO_RAD       (A6_PI / 180.0f)
#define A6_RAD_TO_DEG       (180.0f / A6_PI)
#define A6_ANGLE_TOL_DEG    1e-3f
#define A6_LENGTH_TOL_M     1e-6f
#define A6_REACH_EPS        1e-5f
#define A6_SHOULDER_EPS     1e-6f
#define A6_WRIST_SINGULAR   1e-4f
#define A6_ELBOW_SINGULAR   1e-4f

typedef struct {
    float v[3][3];
} A6Mat3_t;

static float A6_WrapRad(float angle)
{
    angle = fmodf(angle, A6_TWO_PI);
    if (angle > A6_PI)
    {
        angle -= A6_TWO_PI;
    }
    else if (angle <= -A6_PI)
    {
        angle += A6_TWO_PI;
    }
    return angle;
}

static bool A6_Near(float value, float expected, float tol)
{
    return fabsf(value - expected) <= tol;
}

static A6Mat3_t A6_RotZ(float angle)
{
    const float c = cosf(angle);
    const float s = sinf(angle);
    const A6Mat3_t m = {{{c, -s, 0.0f}, {s, c, 0.0f}, {0.0f, 0.0f, 1.0f}}};

    return m;
}

static A6Mat3_t A6_Mul(A6Mat3_t a, A6Mat3_t b)
{
    A6Mat3_t out;

    for (uint8_t i = 0U; i < 3U; ++i)
    {
        for (uint8_t j = 0U; j < 3U; ++j)
        {
            out.v[i][j] = a.v[i][0] * b.v[0][j] + a.v[i][1] * b.v[1][j] + a.v[i][2] * b.v[2][j];
        }
    }
    return out;
}

/* a^T * b */
static A6Mat3_t A6_MulTransposeLeft(A6Mat3_t a, A6Mat3_t b)
{
    A6Mat3_t out;

    for (uint8_t i = 0U; i < 3U; ++i)
    {
        for (uint8_t j = 0U; j < 3U; ++j)
        {
            out.v[i][j] = a.v[0][i] * b.v[0][j] + a.v[1][i] * b.v[1][j] + a.v[2][i] * b.v[2][j];
        }
    }
    return out;
}

/* R3' = Rz(t1) * Rx(-90) * Rz(t2+t3) * Rx(-90)：坐标系 4 在 t4 = 0 时的姿态 */
static A6Mat3_t A6_FrameFour(float t1, float t23)
{
    const A6Mat3_t rx_neg90 = {{{1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, -1.0f, 0.0f}}};

    return A6_Mul(A6_Mul(A6_Mul(A6_RotZ(t1), rx_neg90), A6_RotZ(t23)), rx_neg90);
}

bool IkAnalytic6_MakeParam(const DH_Param_t table[IK_ANALYTIC6_JOINTS], IkAnalytic6Param_t *out)
{
    IkAnalytic6Param_t param;

    if (table == NULL)
    {
        return false;
    }
    if (!A6_Near(table[0].alpha_deg, 0.0f, A6_ANGLE_TOL_DEG) ||
        !A6_Near(table[0].a_m, 0.0f, A6_LENGTH_TOL_M) || !A6_Near(table[0].d_m, 0.0f, A6_LENGTH_TOL_M) ||
        !A6_Near(table[1].alpha_deg, -90.0f, A6_ANGLE_TOL_DEG) ||
        !A6_Near(table[1].a_m, 0.0f, A6_LENGTH_TOL_M) || !A6_Near(table[1].d_m, 0.0f, A6_LENGTH_TOL_M) ||
        !A6_Near(table[2].alpha_deg, 0.0f, A6_ANGLE_TOL_DEG) || !A6_Near(table[2].d_m, 0.0f, A6_LENGTH_TOL_M) ||
        !A6_Near(table[3].alpha_deg, -90.0f, A6_ANGLE_TOL_DEG) ||
        !A6_Near(table[4].alpha_deg, 90.0f, A6_ANGLE_TOL_DEG) ||
        !A6_Near(table[4].a_m, 0.0f, A6_LENGTH_TOL_M) || !A6_Near(table[4].d_m, 0.0f, A6_LENGTH_TOL_M) ||
        !A6_Near(table[5].alpha_deg, -90.0f, A6_ANGLE_TOL_DEG) ||
        !A6_Near(table[5].a_m, 0.0f, A6_LENGTH_TOL_M) || !A6_Near(table[5].d_m, 0.0f, A6_LENGTH_TOL_M))
    {
        return false;
    }

    param.a2_m = table[2].a_m;
    param.a3_m = table[3].a_m;
    param.d4_m = table[3].d_m;
    param.l_m = hypotf(param.a3_m, param.d4_m);
    param.psi_rad = atan2f(param.d4_m, param.a3_m);
    /* 任一连杆长度为 0 时两连杆平面解退化 */
    if (fabsf(param.a2_m) <= A6_LENGTH_TOL_M || param.l_m <= A6_LENGTH_TOL_M)
    {
        return false;
    }
    for (uint8_t i = 0U; i < IK_ANALYTIC6_JOINTS; ++i)
    {
        param.theta_offset_rad[i] = table[i].theta_offset_deg * A6_DEG_TO_RAD;
    }
    if (out != NULL)
    {
        *out = param;
    }
    return true;
}

bool IkAnalytic6_IsSupported(const DH_Param_t table[IK_ANALYTIC6_JOINTS])
{
    return IkAnalytic6_MakeParam(table, NULL);
}

bool IkAnalytic6_ComputeBranch(const DH_Param_t table[IK_ANALYTIC6_JOINTS],
                               const float q_deg[IK_ANALYTIC6_JOINTS], IkAnalyticBranch_t *out_branch)
{
    IkAnalytic6Param_t param;
    float theta[IK_ANALYTIC6_JOINTS];
    IkAnalyticBranch_t branch = {true, 1, 1, 1};

    if (q_deg == NULL || out_branch == NULL || !IkAnalytic6_MakeParam(table, &param))
    {
        return false;
    }
    for (uint8_t i = 0U; i < IK_ANALYTIC6_JOINTS; ++i)
    {
        theta[i] = q_deg[i] * A6_DEG_TO_RAD + param.theta_offset_rad[i];
        if (!isfinite(theta[i]))
        {
            return false;
        }
    }

    {
        const float d = A6_WrapRad(theta[2] + param.psi_rad);
        /* 腕心在坐标系 1 里的 X，符号决定肩前/后 */
        const float x = param.a2_m * cosf(theta[1]) + param.l_m * cosf(theta[1] + d);

        branch.shoulder = x < 0.0f ? -1 : 1;
        branch.elbow = d < 0.0f ? -1 : 1;
        branch.wrist = sinf(theta[4]) > 0.0f ? -1 : 1;
    }
    *out_branch = branch;
    return true;
}

void IkAnalytic6_Solve(const IkAnalytic6Param_t *param, const float target[4][4],
                       const IkAnalyticBranch_t *branch, float hold_j0_deg, float hold_j3_deg, float shoulder_radius_m,
                       float wrist_angle_deg, IkAnalyticResult_t *out)
{
    A6Mat3_t rot;
    float theta[IK_ANALYTIC6_JOINTS];
    float t1;
    float x;
    float w;
    float cd;
    float d;

    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (param == NULL || target == NULL || branch == NULL || !branch->valid)
    {
        out->status = IK_ANALYTIC6_BAD_PARAM;
        return;
    }
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        for (uint8_t j = 0U; j < 4U; ++j)
        {
            if (!isfinite(target[i][j]))
            {
                out->status = IK_ANALYTIC6_BAD_PARAM;
                return;
            }
        }
        for (uint8_t j = 0U; j < 3U; ++j)
        {
            rot.v[i][j] = target[i][j];
        }
    }

    {
        const bool back = branch->shoulder < 0;
        const bool elbow_neg = branch->elbow < 0;
        const bool wrist_pos = branch->wrist < 0;
        const float px = target[0][3];
        const float py = target[1][3];
        const float pz = target[2][3];
        const float r = hypotf(px, py);

        /* ---- 腕心：J0 ~ J2 ---- */
        const float radius = shoulder_radius_m > A6_SHOULDER_EPS ? shoulder_radius_m : A6_SHOULDER_EPS;

        if (r > radius)
        {
            t1 = back ? atan2f(-py, -px) : atan2f(py, px);
            x = back ? -r : r;
        }
        else
        {
            /* 肩奇异：腕心在 J0 轴附近，J0 保持当前角，X 取腕心在该方向上的投影。
             * 垂直于该方向的分量（<= radius）不再跟踪。后分支 J0 转 180 度，X 取反 */
            const float t1_hold = hold_j0_deg * A6_DEG_TO_RAD + param->theta_offset_rad[0];
            const float proj = px * cosf(t1_hold) + py * sinf(t1_hold);

            t1 = back ? t1_hold + A6_PI : t1_hold;
            x = back ? -proj : proj;
            out->shoulder_singular = 1U;
        }
        w = -pz;

        cd = (x * x + w * w - param->a2_m * param->a2_m - param->l_m * param->l_m) /
             (2.0f * param->a2_m * param->l_m);
        if (!(fabsf(cd) <= 1.0f + A6_REACH_EPS))    /* NaN 也走这里 */
        {
            out->status = IK_ANALYTIC6_OUT_OF_REACH;
            return;
        }
        out->elbow_singular = fabsf(cd) >= 1.0f - A6_ELBOW_SINGULAR ? 1U : 0U;
        cd = cd > 1.0f ? 1.0f : (cd < -1.0f ? -1.0f : cd);
        d = acosf(cd);
        if (elbow_neg)
        {
            d = -d;
        }
        theta[0] = t1;
        theta[2] = d - param->psi_rad;
        theta[1] = atan2f(w, x) - atan2f(param->l_m * sinf(d), param->a2_m + param->l_m * cd);

        /* ---- 球腕：J3 ~ J5，M = Rz(t4) * Ry(-t5) * Rz(t6) ---- */
        {
            const A6Mat3_t m = A6_MulTransposeLeft(A6_FrameFour(theta[0], theta[1] + theta[2]), rot);
            const float sb = hypotf(m.v[0][2], m.v[1][2]);
            const float cb = m.v[2][2];
            float a;
            float b;
            float c;

            const float wrist_tol = sinf(wrist_angle_deg * A6_DEG_TO_RAD);

            if (sb > (wrist_tol > A6_WRIST_SINGULAR ? wrist_tol : A6_WRIST_SINGULAR))
            {
                b = atan2f(sb, cb);
                a = atan2f(m.v[1][2], m.v[0][2]);
                c = atan2f(m.v[2][1], -m.v[2][0]);
                if (wrist_pos)
                {
                    b = -b;
                    a = atan2f(-m.v[1][2], -m.v[0][2]);
                    c = atan2f(-m.v[2][1], m.v[2][0]);
                }
            }
            else
            {
                /* 腕奇异：t4 和 t6 同轴，只有两者之和有意义 */
                out->wrist_singular = 1U;
                a = hold_j3_deg * A6_DEG_TO_RAD + param->theta_offset_rad[3];     /* J3 保持进入奇异前的角度，不归零 */
                if (cb > 0.0f)
                {
                    b = 0.0f;
                    c = atan2f(m.v[1][0], m.v[0][0]) - a;      /* t4 + t6 不变 */
                }
                else
                {
                    b = A6_PI;
                    c = atan2f(m.v[1][0], -m.v[0][0]) + a;     /* t4 - t6 不变 */
                }
            }
            theta[3] = a;
            theta[4] = -b;
            theta[5] = c;
        }
    }

    for (uint8_t i = 0U; i < IK_ANALYTIC6_JOINTS; ++i)
    {
        out->q_deg[i] = A6_WrapRad(theta[i] - param->theta_offset_rad[i]) * A6_RAD_TO_DEG;
    }
    out->status = IK_ANALYTIC6_OK;
}
