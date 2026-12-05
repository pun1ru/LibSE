#include "ik_analytic.h"
#include "ik_analytic6.h"
#include "ik_srs7.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define IK_AN_PI                3.14159265358979323846f
#define IK_AN_DEG_TO_RAD        (IK_AN_PI / 180.0f)
#define IK_AN_MAX_TURNS         2           /* 多圈映射向两侧各试几圈 */

IkTopology_t IkAnalytic_Detect(const DH_Param_t *table, uint8_t n)
{
    if (table == NULL)
    {
        return IK_TOPO_NONE;
    }
    if (n == IK_SRS7_JOINTS)
    {
        IkSrs7Param_t srs;
        //判断是否符合srs构型
        if (IkSrs7_MakeSrsParam(table, &srs))
        {
            return IK_TOPO_SRS7;
        }
    }
    else if (n == IK_ANALYTIC6_JOINTS)
    {   //判断是否puma构型
        if (IkAnalytic6_IsSupported(table))
        {
            return IK_TOPO_ANALYTIC6;
        }
    }
    return IK_TOPO_NONE;
}
//检查是否有解析解
bool IkAnalytic_IsAvailable(IkTopology_t topology)
{
    return topology == IK_TOPO_SRS7 || topology == IK_TOPO_ANALYTIC6;
}

uint8_t IkAnalytic_BranchIndex(const IkAnalyticBranch_t *branch)
{
    if (branch == NULL || !branch->valid)
    {
        return IK_ANALYTIC_BRANCH_COUNT;
    }
    return (uint8_t)((branch->shoulder < 0 ? 1U : 0U) |
                     (branch->elbow < 0 ? 2U : 0U) |
                     (branch->wrist < 0 ? 4U : 0U));
}

void IkAnalytic_BranchFromIndex(uint8_t index, IkAnalyticBranch_t *branch)
{
    if (branch == NULL)
    {
        return;
    }
    branch->valid = index < IK_ANALYTIC_BRANCH_COUNT;
    branch->shoulder = (index & 1U) != 0U ? -1 : 1;
    branch->elbow = (index & 2U) != 0U ? -1 : 1;
    branch->wrist = (index & 4U) != 0U ? -1 : 1;
}

/* ====================== 内部工具 ====================== */

static uint8_t ExpectedJoints(IkTopology_t topology)
{
    switch (topology)
    {
    case IK_TOPO_SRS7:
        return IK_SRS7_JOINTS;
    case IK_TOPO_ANALYTIC6:
        return IK_ANALYTIC6_JOINTS;
    default:
        return 0U;
    }
}

static float WrapDeg180(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f)
    {
        angle -= 360.0f;
    }
    else if (angle <= -180.0f)
    {
        angle += 360.0f;
    }
    return angle;
}

/* theta 离 0 / 180 是否在 tol_deg 以内：|sin(theta)| <= sin(tol) */
static uint8_t NearZeroOrPi(float theta_rad, float tol_deg)
{
    return fabsf(sinf(theta_rad)) <= sinf(tol_deg * IK_AN_DEG_TO_RAD) ? 1U : 0U;
}

static bool AllFinite(const float *values, uint8_t n)
{
    for (uint8_t i = 0U; i < n; ++i)
    {
        if (!isfinite(values[i]))
        {
            return false;
        }
    }
    return true;
}

/* ====================== 当前分支 / 当前奇异 ====================== */

bool IkAnalytic_ComputeBranch(IkTopology_t topology, const DH_Param_t *dh,
                              const float q_deg[], IkAnalyticBranch_t *out)
{
    if (dh == NULL || q_deg == NULL || out == NULL)
    {
        return false;
    }
    switch (topology)
    {
    case IK_TOPO_SRS7:
        return IkSrs7_ComputeBranch(dh, q_deg, out);
    case IK_TOPO_ANALYTIC6:
        return IkAnalytic6_ComputeBranch(dh, q_deg, out);
    default:
        return false;
    }
}

bool IkAnalytic_DetectSingular(IkTopology_t topology, const DH_Param_t *dh,
                               const float q_deg[], const IkAnalyticSingularParam_t *sing,
                               IkAnalyticSingular_t *out)
{
    IkAnalyticSingular_t s = {0U, 0U, 0U};
    const float angle_deg = sing != NULL ? sing->angle_deg : IK_ANALYTIC_SING_ANGLE_DEG_DEFAULT;
    const float radius_m = sing != NULL ? sing->radius_m : IK_ANALYTIC_SING_RADIUS_M_DEFAULT;

    if (dh == NULL || q_deg == NULL || out == NULL || !(angle_deg > 0.0f) || !(radius_m > 0.0f))
    {
        return false;
    }
    if (topology == IK_TOPO_ANALYTIC6)
    {
        IkAnalytic6Param_t param;
        float theta[IK_ANALYTIC6_JOINTS];
        float frame[4][4];

        if (!IkAnalytic6_MakeParam(dh, &param))
        {
            return false;
        }
        for (uint8_t i = 0U; i < IK_ANALYTIC6_JOINTS; ++i)
        {
            theta[i] = q_deg[i] * IK_AN_DEG_TO_RAD + param.theta_offset_rad[i];
        }
        s.wrist = NearZeroOrPi(theta[4], angle_deg);                       /* 腕 pitch */
        s.elbow = NearZeroOrPi(theta[2] + param.psi_rad, angle_deg);       /* 肘 pitch：d = t3 + psi */
        /* 坐标系 4/5/6 原点重合在腕心，FK 的位置就是腕心 */
        DH_ForwardKinematics(dh, q_deg, IK_ANALYTIC6_JOINTS, frame);
        s.shoulder = hypotf(frame[0][3], frame[1][3]) <= radius_m ? 1U : 0U;
    }
    else if (topology == IK_TOPO_SRS7)
    {
        IkSrs7Param_t param;
        float theta[IK_SRS7_JOINTS];

        if (!IkSrs7_MakeSrsParam(dh, &param))
        {
            return false;
        }
        for (uint8_t i = 0U; i < IK_SRS7_JOINTS; ++i)
        {
            theta[i] = q_deg[i] * IK_AN_DEG_TO_RAD + param.theta_offset_rad[i];
        }
        /* 肩 / 腕是 ZXZXZ 分解，中间那根（J1 / J5）pitch 为 0 / 180 时退化；肘取 J3 */
        s.shoulder = NearZeroOrPi(theta[1], angle_deg);
        s.elbow = NearZeroOrPi(theta[3], angle_deg);
        s.wrist = NearZeroOrPi(theta[5], angle_deg);
    }
    else
    {
        return false;
    }
    *out = s;
    return true;
}

/* ====================== 按拓扑解 8 组 ====================== */

/* 取臂角：psi_in 非空直接用；空则由当前关节角算当前臂角。六轴恒 0 */
static bool ResolvePsi(const IkAnalyticContext_t *ctx, const IkSrs7Param_t *srs,
                       const float *psi_in, float *psi_out)
{
    if (ctx->topology != IK_TOPO_SRS7)
    {
        *psi_out = 0.0f;
        return true;
    }
    if (psi_in != NULL)
    {
        *psi_out = *psi_in;
        return isfinite(*psi_out);
    }
    return IkSrs7_ComputeArmAngle(ctx->dh, srs, ctx->current_deg, psi_out);
}

static IkAnalyticStatus_t SolveAllBranches(const IkAnalyticContext_t *ctx, const float target[4][4],
                                           const float *psi_in, float *psi_used,
                                           IkAnalyticResult_t results[IK_ANALYTIC_BRANCH_COUNT])
{
    if (ctx->topology == IK_TOPO_SRS7)
    {
        IkSrs7Param_t srs;

        if (!IkSrs7_MakeSrsParam(ctx->dh, &srs))
        {
            return IK_ANALYTIC_BAD_PARAM;
        }
        if (!ResolvePsi(ctx, &srs, psi_in, psi_used))
        {
            return IK_ANALYTIC_REF_DEGENERATE;      /* 当前臂角算不出来，参考平面退化 */
        }
        IkSrs7_SolveAllBranches(&srs, target, *psi_used, results);
        return IK_ANALYTIC_OK;
    }
    if (ctx->topology == IK_TOPO_ANALYTIC6)
    {
        IkAnalytic6Param_t puma;

        if (!IkAnalytic6_MakeParam(ctx->dh, &puma))
        {
            return IK_ANALYTIC_BAD_PARAM;
        }
        const float radius_m = ctx->singular != NULL ? ctx->singular->radius_m
                                                     : IK_ANALYTIC_SING_RADIUS_M_DEFAULT;
        const float angle_deg = ctx->singular != NULL ? ctx->singular->angle_deg
                                                      : IK_ANALYTIC_SING_ANGLE_DEG_DEFAULT;

        *psi_used = 0.0f;
        for (uint8_t i = 0U; i < IK_ANALYTIC_BRANCH_COUNT; ++i)
        {
            IkAnalyticBranch_t branch;

            IkAnalytic_BranchFromIndex(i, &branch);
            IkAnalytic6_Solve(&puma, target, &branch, ctx->abs_deg[0], radius_m, angle_deg, &results[i]);
        }
        return IK_ANALYTIC_OK;
    }
    return IK_ANALYTIC_UNSUPPORTED;
}

/* ====================== 限位筛选 + 多圈映射 ====================== */

/* 把一组单圈解映射到当前圈：每个关节在 [-IK_AN_MAX_TURNS, +IK_AN_MAX_TURNS] 圈里，
 * 取落在限位内、且离当前角最近的那个。任一关节没有候选则整组被筛掉。 */
static bool MapToLimits(const IkAnalyticContext_t *ctx, const float solution_deg[], float out_deg[])
{
    for (uint8_t i = 0U; i < ctx->joint_count; ++i)
    {
        const float multi_deg = ctx->current_deg[i];
        const float abs_deg = ctx->abs_deg[i];
        const float base_deg = multi_deg + WrapDeg180(solution_deg[i] - abs_deg);
        const float limit_min = multi_deg + (ctx->limit_min_deg[i] - abs_deg);
        const float limit_max = multi_deg + (ctx->limit_max_deg[i] - abs_deg);
        float best_deg = 0.0f;
        float best_error = 0.0f;
        bool found = false;

        if (!(limit_min < limit_max))
        {
            return false;
        }
        for (int8_t turns = -IK_AN_MAX_TURNS; turns <= IK_AN_MAX_TURNS; ++turns)
        {
            const float candidate = base_deg + (float)turns * 360.0f;
            float error;

            if (candidate < limit_min || candidate > limit_max)
            {
                continue;
            }
            error = fabsf(candidate - multi_deg);
            if (!found || error < best_error)
            {
                found = true;
                best_deg = candidate;
                best_error = error;
            }
        }
        if (!found)
        {
            return false;
        }
        out_deg[i] = best_deg;
    }
    return true;
}

/* 代价：目标角到当前角的关节差，按权重的平方和 */
static float Cost(const IkAnalyticContext_t *ctx, const float q_deg[])
{
    float cost = 0.0f;

    for (uint8_t i = 0U; i < ctx->joint_count; ++i)
    {
        const float dq = q_deg[i] - ctx->current_deg[i];
        const float w = ctx->weight != NULL ? ctx->weight[i] : 1.0f;

        cost += w * dq * dq;
    }
    return cost;
}

/* ====================== 六轴奇异退化 ====================== */

/* 六轴腕奇异（J4 pitch = 0 / 180）时 J3 与 J5 同轴，只有两者之和（pitch=0）或之差（pitch=180）有意义。
 * 求解器此时把 J3 取 0、其余全塞给 J5，会让 J3 突然跳变。
 * 这里保持姿态不变，让 J3 留在当前角，把差值转移给 J5。其他关节和非奇异的解都不动。
 * q 为单圈解（deg），原地修改。 */
static void KeepWristCoaxialSplit(const IkAnalyticContext_t *ctx, const IkAnalyticResult_t *res,
                                  float q[])
{
    IkAnalytic6Param_t param;
    float delta;
    float theta4;

    if (ctx->topology != IK_TOPO_ANALYTIC6 || res->wrist_singular == 0U ||
        !IkAnalytic6_MakeParam(ctx->dh, &param))
    {
        return;
    }
    delta = WrapDeg180(q[3] - ctx->abs_deg[3]);         /* J3 从解到当前角要挪的量取反 */
    theta4 = q[4] * IK_AN_DEG_TO_RAD + param.theta_offset_rad[4];
    /* pitch≈0：t4 + t6 不变；pitch≈180：t4 - t6 不变 */
    q[5] += cosf(theta4) > 0.0f ? delta : -delta;
    q[3] = ctx->abs_deg[3];
}

/* ====================== 通用入口 ====================== */

bool IkAnalytic_Solve(const IkAnalyticContext_t *ctx, const float target[4][4],
                      const float *psi_deg, IkAnalyticSolution_t *out)
{
    IkAnalyticResult_t results[IK_ANALYTIC_BRANCH_COUNT];
    float psi_used = 0.0f;
    float best_q[IK_ANALYTIC_MAX_JOINTS];
    float best_cost = 0.0f;
    uint8_t best_index = IK_ANALYTIC_BRANCH_COUNT;
    bool saw_degenerate = false;
    IkAnalyticStatus_t status;

    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));

    /* 1) 检查输入：构型、关节数、指针、角度是否有限、目标位姿是否有限 */
    if (ctx == NULL || target == NULL || ctx->dh == NULL || ctx->current_deg == NULL ||
        ctx->abs_deg == NULL || ctx->limit_min_deg == NULL || ctx->limit_max_deg == NULL)
    {
        out->status = IK_ANALYTIC_BAD_PARAM;
        return false;
    }
    if (!IkAnalytic_IsAvailable(ctx->topology))
    {
        out->status = IK_ANALYTIC_UNSUPPORTED;
        return false;
    }
    if (ctx->joint_count != ExpectedJoints(ctx->topology) ||
        !AllFinite(ctx->current_deg, ctx->joint_count) || !AllFinite(ctx->abs_deg, ctx->joint_count) ||
        !AllFinite(ctx->limit_min_deg, ctx->joint_count) || !AllFinite(ctx->limit_max_deg, ctx->joint_count) ||
        (ctx->weight != NULL && !AllFinite(ctx->weight, ctx->joint_count)))
    {
        out->status = IK_ANALYTIC_BAD_PARAM;
        return false;
    }
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        if (!AllFinite(target[i], 4U))
        {
            out->status = IK_ANALYTIC_BAD_PARAM;
            return false;
        }
    }

    /* 2) 当前分支 + 当前奇异检测（只上报，不处理） */
    if (!IkAnalytic_ComputeBranch(ctx->topology, ctx->dh, ctx->current_deg, &out->current_branch) ||
        !IkAnalytic_DetectSingular(ctx->topology, ctx->dh, ctx->current_deg, ctx->singular, &out->current_singular))
    {
        out->status = IK_ANALYTIC_BAD_PARAM;
        return false;
    }

    /* 3) 按拓扑解 8 组 */
    status = SolveAllBranches(ctx, target, psi_deg, &psi_used, results);
    if (status != IK_ANALYTIC_OK)
    {
        out->status = status;
        return false;
    }
    out->psi_deg = psi_used;

    /* 4) 限位筛选 + 5) 代价选最优 */
    for (uint8_t i = 0U; i < IK_ANALYTIC_BRANCH_COUNT; ++i)
    {
        float mapped[IK_ANALYTIC_MAX_JOINTS];
        float q_single[IK_ANALYTIC_MAX_JOINTS];
        float cost;

        if (results[i].status != IK_ANALYTIC_OK)
        {
            saw_degenerate = saw_degenerate || results[i].status == IK_ANALYTIC_REF_DEGENERATE;
            continue;
        }
        ++out->solved_count;
        memcpy(q_single, results[i].q_deg, sizeof(q_single));
        KeepWristCoaxialSplit(ctx, &results[i], q_single);
        if (!MapToLimits(ctx, q_single, mapped))
        {
            continue;
        }
        ++out->feasible_count;
        cost = Cost(ctx, mapped);
        if (best_index == IK_ANALYTIC_BRANCH_COUNT || cost < best_cost)    /* 严格小于：平手取编号小的 */
        {
            best_index = i;
            best_cost = cost;
            memcpy(best_q, mapped, sizeof(best_q));
        }
    }

    if (out->solved_count == 0U)
    {
        out->status = saw_degenerate ? IK_ANALYTIC_REF_DEGENERATE : IK_ANALYTIC_OUT_OF_REACH;
        return false;
    }
    if (best_index == IK_ANALYTIC_BRANCH_COUNT)
    {
        out->status = IK_ANALYTIC_OUT_OF_LIMIT;
        return false;
    }

    memset(out->q_deg, 0, sizeof(out->q_deg));
    memcpy(out->q_deg, best_q, (size_t)ctx->joint_count * sizeof(float));
    IkAnalytic_BranchFromIndex(best_index, &out->branch);
    out->cost = best_cost;
    out->solution_singular.shoulder = results[best_index].shoulder_singular;
    out->solution_singular.elbow = results[best_index].elbow_singular;
    out->solution_singular.wrist = results[best_index].wrist_singular;
    out->status = IK_ANALYTIC_OK;
    return true;
}
