#include "arm_ik.h"

#include <math.h>
#include <string.h>

#include "algorism.h"
#include "arm_jointctrl.h"
#include "position_tran.h"

#define ARM_IK_RAD_TO_DEG       (180.0f / 3.14159265358979323846f)

/* 通用解析逆解：用当前观测角（多圈）、单圈绝对角、绝对限位和权重调 IkAnalytic_Solve，
 * 自动选分支和圈数。成功时 next_deg 为多圈关节目标。 */
static ArmIkResult_t Arm_SolveAnalytic(Arm_t *arm, const float target[4][4],
                                       const float *weight,
                                       float next_deg[ARM_MAX_JOINTS],
                                       IkAnalyticSolution_t *solution)
{
    IkAnalyticContext_t ctx;
    float limit_min_deg[ARM_MAX_JOINTS];
    float limit_max_deg[ARM_MAX_JOINTS];
    const uint8_t n = arm->config.param.joint_count;

    for (uint8_t i = 0U; i < n; ++i) {
        limit_min_deg[i] = arm->config.param.limit[i].min_deg;
        limit_max_deg[i] = arm->config.param.limit[i].max_deg;
    }
    ctx.topology = arm->ik_topology;
    ctx.dh = arm->config.param.dh;
    ctx.joint_count = n;
    ctx.current_deg = arm->observer.joint_deg;
    ctx.abs_deg = arm->observer.joint_abs_deg;
    ctx.limit_min_deg = limit_min_deg;
    ctx.limit_max_deg = limit_max_deg;
    ctx.weight = weight;
    ctx.singular = &arm->config.param.ik.singular;

    (void)IkAnalytic_Solve(&ctx, target, NULL, solution);
    arm->ik.analytic_status = solution->status;
    switch (solution->status) {
    case IK_ANALYTIC_OK:
        for (uint8_t i = 0U; i < n; ++i) {
            next_deg[i] = solution->q_deg[i];
        }
        return ARM_IK_OK;
    case IK_ANALYTIC_OUT_OF_REACH:
        return ARM_IK_OUT_OF_REACH;
    case IK_ANALYTIC_REF_DEGENERATE:
        return ARM_IK_REF_DEGENERATE;
    case IK_ANALYTIC_OUT_OF_LIMIT:
        return ARM_IK_OUT_OF_LIMIT;
    case IK_ANALYTIC_UNSUPPORTED:
        return ARM_IK_UNSUPPORTED;
    default:
        return ARM_IK_BAD_PARAM;
    }
}

static void Arm_RecordAnalyticPoseError(Arm_t *arm,
                                        const float target[4][4]);

/* 把一次成功的解析解写进关节目标和 IK 状态 */
static void Arm_ApplyAnalyticSolution(Arm_t *arm, const float target[4][4],
                                      const float next_target_deg[ARM_MAX_JOINTS],
                                      const IkAnalyticSolution_t *solution)
{
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i) {
        const uint8_t bit = (uint8_t)(1U << i);

        if ((arm->host.host_closed_loop_mask & bit) == 0U) {
            PIDReset(&arm->joint_ctrl[i].pid);
        }
        arm->ik.reference_deg[i] = arm->joint_ctrl[i].target_deg;
        arm->joint_ctrl[i].target_deg = next_target_deg[i];
        arm->host.host_target_deg[i] = next_target_deg[i];
    }
    for (uint8_t row = 0U; row < 4U; ++row) {
        for (uint8_t column = 0U; column < 4U; ++column) {
            arm->ik.target[row][column] = target[row][column];
        }
    }
    arm->host.host_target_valid_mask = Arm_AllJointsMask(arm);
    arm->host.host_closed_loop_mask = Arm_AllJointsMask(arm);
    arm->ik.active = 1U;
    arm->ik.limit_mask = 0U;
    arm->ik.step_limited = 0U;
    arm->ik.converged = 1U;
    arm->ik.stalled = 0U;
    arm->ik.stall_cycles = 0U;
    arm->ik.analytic_branch = solution->branch;
#if ARM_IK_ENABLE_SRS7
    arm->ik.analytic_psi_deg = solution->psi_deg;
#endif
    arm->ik.analytic_valid = 1U;
    arm->ik.analytic_shoulder_singular = solution->current_singular.shoulder;
    arm->ik.analytic_elbow_singular = solution->current_singular.elbow;
    arm->ik.analytic_wrist_singular = solution->current_singular.wrist;
    Arm_RecordAnalyticPoseError(arm, target);
}

static void Arm_RecordAnalyticPoseError(Arm_t *arm,
                                        const float target[4][4])
{
    float current[4][4];
    float q_deg[ARM_MAX_JOINTS];
    float position_sq = 0.0f;
    float trace = 0.0f;

    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i) {
        q_deg[i] = arm->joint_ctrl[i].target_deg;
    }
    DH_ForwardKinematics(arm->config.param.dh, q_deg, arm->config.param.joint_count,
                         current);
    for (uint8_t i = 0U; i < 3U; ++i) {
        const float delta = current[i][3] - target[i][3];

        position_sq += delta * delta;
    }
    for (uint8_t row = 0U; row < 3U; ++row) {
        for (uint8_t column = 0U; column < 3U; ++column) {
            trace += current[row][column] * target[row][column];
        }
    }
    arm->ik.pos_err_m = sqrtf(position_sq);
    {
        float cosine = 0.5f * (trace - 1.0f);

        cosine = cosine > 1.0f ? 1.0f : (cosine < -1.0f ? -1.0f : cosine);
        arm->ik.rot_err_deg = acosf(cosine) * ARM_IK_RAD_TO_DEG;
    }
}

bool Arm_SetIkType(Arm_t *arm, ArmIkType_t type)
{
    if (arm == NULL ||
        (type != ARM_IK_TYPE_NUMERIC && type != ARM_IK_TYPE_ANALYTIC)) {
        return false;
    }
    if (type == ARM_IK_TYPE_ANALYTIC && !IkAnalytic_IsAvailable(arm->ik_topology)) {
        return false;   /* 当前构型没有解析解（目前只有 SRS7 有） */
    }
    if (arm->ik_type != type) {
        Arm_StopIk(arm);
        arm->ik_type = type;
    }
    return true;
}

void Arm_StopIk(Arm_t *arm)
{
    if (arm != NULL) {
        arm->ik.active = 0U;
        arm->ik.analytic_valid = 0U;
    }
}

ArmIkResult_t Arm_SetIkTarget(Arm_t *arm, const float target[4][4], const float *weight)
{
    if (arm == NULL || target == NULL) {
        return ARM_IK_BAD_PARAM;
    }
    if (arm->ik_type == ARM_IK_TYPE_NUMERIC) {
        return Arm_SetNumericIkTarget(arm, target, weight);
    }
    return Arm_SetAnalyticIkTarget(arm, target, weight);
}

ArmIkResult_t Arm_SetNumericIkTarget(Arm_t *arm, const float target[4][4], const float *weight)
{
    const ArmIkParam_t *param;
    const float *use_weight;
    bool keep_reference;

    if (arm->state != ARM_HOST && arm->state != ARM_IK && arm->state != ARM_TRAJ_CART)
    {
        return ARM_IK_WRONG_STATE;
    }
    /* 不在这里切类型：逆解类型由 Arm_Init 按配置和构型决定，这里只存目标；解析类型由 Arm_StepIk 每周期求解 */
    param = &arm->config.param.ik;
    use_weight = weight != NULL ? weight : param->weight;
    if (!IkNumeric_IsValidParam(&param->numeric) || !IkNumeric_IsValidWeights(use_weight, arm->config.param.joint_count))
    {
        return ARM_IK_BAD_PARAM;
    }
    /* 目标可能先于第一个 HOST 控制周期到达：先锁存本次进入的限位并对齐，再设目标 */
    if (arm->host.host_align_pending != 0U)
    {
        Arm_AlignHostTarget(arm);
        arm->host.host_align_pending = 0U;
        arm->host.ctrl_align_pending = 0U;
    }

    keep_reference = arm->ik.active != 0U;
    if (!keep_reference)
    {
        for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
        {
            arm->ik.reference_deg[i] = arm->joint_ctrl[i].target_deg;
        }
        arm->ik.stall_cycles = 0U;
        arm->ik.stalled = 0U;
    }
    for (unsigned int r = 0U; r < 4U; ++r)
    {
        for (unsigned int c = 0U; c < 4U; ++c)
        {
            arm->ik.target[r][c] = target[r][c];
        }
    }
    memcpy(arm->ik.weight, use_weight, (size_t)arm->config.param.joint_count * sizeof(float));

    /* 新进入闭环的关节 PID 从零开始，已在闭环的保持积分 */
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        if ((arm->host.host_closed_loop_mask & (uint8_t)(1U << i)) == 0U)
        {
            PIDReset(&arm->joint_ctrl[i].pid);
        }
        arm->host.host_target_deg[i] = arm->joint_ctrl[i].target_deg;
    }
    arm->host.host_target_valid_mask = Arm_AllJointsMask(arm);
    arm->host.host_closed_loop_mask = Arm_AllJointsMask(arm);
    arm->ik.active = 1U;
    arm->ik.analytic_valid = 0U;
    return ARM_IK_OK;
}

ArmIkResult_t Arm_SetAnalyticIkTarget(Arm_t *arm, const float target[4][4], const float *weight)
{
    IkAnalyticSolution_t solution;
    const float *use_weight;
    float next_target_deg[ARM_MAX_JOINTS];
    ArmIkResult_t result;

    if (arm == NULL || target == NULL) {
        return ARM_IK_BAD_PARAM;
    }
    if (arm->state != ARM_HOST && arm->state != ARM_IK && arm->state != ARM_TRAJ_CART) {
        return ARM_IK_WRONG_STATE;
    }
    if (!IkAnalytic_IsAvailable(arm->ik_topology)) {
        return ARM_IK_UNSUPPORTED;
    }
    use_weight = weight != NULL ? weight : arm->config.param.ik.weight;
    if (!IkNumeric_IsValidWeights(use_weight, arm->config.param.joint_count)) {
        return ARM_IK_BAD_PARAM;
    }
    (void)Arm_SetIkType(arm, ARM_IK_TYPE_ANALYTIC);

    if (arm->host.host_align_pending != 0U) {
        Arm_AlignHostTarget(arm);
        arm->host.host_align_pending = 0U;
        arm->host.ctrl_align_pending = 0U;
    }
    result = Arm_SolveAnalytic(arm, target, use_weight, next_target_deg, &solution);
    if (result != ARM_IK_OK) {
        return result;      /* 失败不改目标，也不改权重 */
    }
    memcpy(arm->ik.weight, use_weight, (size_t)arm->config.param.joint_count * sizeof(float));
    Arm_ApplyAnalyticSolution(arm, target, next_target_deg, &solution);
    return ARM_IK_OK;
}

/* 解析逆解的每周期入口：用 ik.target 和 ik.weight 调通用流程求解一次。
 * 分支、臂角（SRS7 取当前观测角算出的臂角）和圈数每周期都由 IkAnalytic_Solve 按代价自动选，不再锁存。
 * 求解失败保持上一周期目标，状态记在 ik.analytic_status。 */
static void Arm_StepAnalyticIk(Arm_t *arm)
{
    IkAnalyticSolution_t solution;
    float next_target_deg[ARM_MAX_JOINTS];

    if (arm->ik.active == 0U ||
        (arm->state != ARM_HOST && arm->state != ARM_IK && arm->state != ARM_TRAJ_CART)) {
        return;
    }
    if (Arm_SolveAnalytic(arm, (const float (*)[4])arm->ik.target, arm->ik.weight,
                          next_target_deg, &solution) != ARM_IK_OK) {
        return;
    }
    Arm_ApplyAnalyticSolution(arm, (const float (*)[4])arm->ik.target, next_target_deg,
                              &solution);
}

void Arm_StepIk(Arm_t *arm)
{
    if (arm == NULL) {
        return;
    }
    switch (arm->ik_type) {
    case ARM_IK_TYPE_NUMERIC:
        Arm_StepNumericIk(arm);
        break;
    case ARM_IK_TYPE_ANALYTIC:
        Arm_StepAnalyticIk(arm);
        break;
    default:
        break;
    }
}

void Arm_StepNumericIk(Arm_t *arm)
{
    const IkNumericParam_t *param = &arm->config.param.ik.numeric;
    ArmIkState_t *ik = &arm->ik;
    IkNumericStep_t step;
    float q[ARM_MAX_JOINTS];
    float limit_min[ARM_MAX_JOINTS];
    float limit_max[ARM_MAX_JOINTS];
    float peak_deg = 0.0f;

    if (ik->active == 0U ||
        (arm->state != ARM_HOST && arm->state != ARM_IK && arm->state != ARM_TRAJ_CART))
    {
        return;
    }
    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        q[i] = arm->joint_ctrl[i].target_deg;
        limit_min[i] = arm->joint_ctrl[i].limit_min_deg;
        limit_max[i] = arm->joint_ctrl[i].limit_max_deg;
    }

    IkNumeric_Step(arm->config.param.dh, arm->config.param.joint_count, q, (const float (*)[4])ik->target, ik->reference_deg, ik->weight,
                   limit_min, limit_max, param, &step);
    if (!step.ok)
    {
        return;   /* 保持上一周期的目标 */
    }

    for (uint8_t i = 0U; i < arm->config.param.joint_count; ++i)
    {
        const float lead = (float)param->max_lead_deg;
        const float observed = arm->observer.joint_deg[i];
        float next = DoubleEdgeLimiter(q[i] + step.dq_deg[i], observed - lead, observed + lead);

        next = DoubleEdgeLimiter(next, limit_min[i], limit_max[i]);
        peak_deg = fmaxf(peak_deg, fabsf(next - q[i]));
        arm->joint_ctrl[i].target_deg = next;
        arm->host.host_target_deg[i] = next;
    }

    ik->pos_err_m = (float)step.pos_err_m;
    ik->rot_err_deg = (float)(step.rot_err_rad * (180.0 / 3.14159265358979323846));
    ik->limit_mask = step.limit_mask;
    ik->step_limited = step.step_limited ? 1U : 0U;
    ik->converged = step.converged ? 1U : 0U;

    /* 没到位却几乎不动：目标够不到，或被限位 / 奇异挡住 */
    if (!step.converged && peak_deg < ARM_IK_STALL_STEP_DEG)
    {
        if (ik->stall_cycles < ARM_IK_STALL_CYCLES)
        {
            ++ik->stall_cycles;
        }
    }
    else
    {
        ik->stall_cycles = 0U;
    }
    ik->stalled = ik->stall_cycles >= ARM_IK_STALL_CYCLES ? 1U : 0U;
}
