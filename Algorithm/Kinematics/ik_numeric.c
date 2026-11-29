#include "ik_numeric.h"

#include <math.h>
#include <string.h>

#include "position_tran.h"

#define IK_MAXN         IK_NUMERIC_MAX_JOINTS
#define IK_DEG_TO_RAD   (3.14159265358979323846f / 180.0f)
#define IK_RAD_TO_DEG   (180.0f / 3.14159265358979323846f)

static float Ik_Max(float a, float b) { return a > b ? a : b; }
static float Ik_Min(float a, float b) { return a < b ? a : b; }

/* 解 A·x = b，A 对称正定（Cholesky）。a 被原地破坏。A 不正定（主元 ≤ 0 或非有限）返回 false */
static bool Ik_SolveSpd6(float a[6][6], const float b[6], float x[6])
{
    float y[6];

    for (unsigned int j = 0U; j < 6U; ++j)
    {
        const float orig = a[j][j];/* 消元前的对角元，作相对判据的基准 */
        float diag = orig;

        for (unsigned int k = 0U; k < j; ++k)
        {
            diag -= a[j][k] * a[j][k];
        }
        /* 相对主元检查：消元后只剩原值的 1e-6 以下（约 float 精度的 8 倍），视为奇异。
         * 取反写法同时挡住 NaN；orig 非有限时 diag 也非有限，由 isfinite 拦截 */
        if (!(diag > 1e-6f * orig) || !(orig > 0.0f) || !isfinite(diag))
        {
            return false;
        }
        a[j][j] = sqrtf(diag);
        for (unsigned int i = j + 1U; i < 6U; ++i)
        {
            float sum = a[i][j];

            for (unsigned int k = 0U; k < j; ++k)
            {
                sum -= a[i][k] * a[j][k];
            }
            a[i][j] = sum / a[j][j];
        }
    }
    for (unsigned int i = 0U; i < 6U; ++i)
    {
        float sum = b[i];

        for (unsigned int k = 0U; k < i; ++k)
        {
            sum -= a[i][k] * y[k];
        }
        y[i] = sum / a[i][i];
    }
    for (int i = 5; i >= 0; --i)
    {
        float sum = y[i];

        for (int k = i + 1; k < 6; ++k)
        {
            sum -= a[k][i] * x[k];
        }
        x[i] = sum / a[i][i];
    }
    return true;
}

static float Ik_Norm3(const float *v)
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

void IkNumeric_DefaultParam(IkNumericParam_t *param)
{
    param->damping = 0.03f;
    param->orientation_length_m = 0.1f;
    param->nullspace_gain = 0.02f;
    param->max_step_deg = 0.2f;
    param->max_pos_err_m = 0.01f;
    param->max_rot_err_rad = 0.05f;
    param->weight_floor = 1e-3f;
    param->converged_pos_m = 5e-4f;
    param->converged_rot_rad = 2e-3f;
    param->max_limit_passes = 4;
    param->max_lead_deg = 5.0f;
}

static bool Ik_Positive(float v)
{
    return isfinite(v) && v > 0.0f;
}

bool IkNumeric_IsValidParam(const IkNumericParam_t *p)
{
    return p != NULL && Ik_Positive(p->damping) && Ik_Positive(p->orientation_length_m) &&
           isfinite(p->nullspace_gain) && p->nullspace_gain >= 0.0f && Ik_Positive(p->max_step_deg) &&
           Ik_Positive(p->max_pos_err_m) && Ik_Positive(p->max_rot_err_rad) && Ik_Positive(p->weight_floor) &&
           p->converged_pos_m >= 0.0f && p->converged_rot_rad >= 0.0f && p->max_limit_passes >= 0;
}

bool IkNumeric_IsValidJointCount(uint8_t n)
{
    return n >= KIN_MIN_JOINTS && n <= IK_MAXN;
}

bool IkNumeric_IsValidWeights(const float *weight, uint8_t n)
{
    float sum = 0.0f;

    if (weight == NULL || !IkNumeric_IsValidJointCount(n))
    {
        return false;
    }
    for (unsigned int i = 0U; i < n; ++i)
    {
        if (!isfinite(weight[i]) || weight[i] < 0.0f)
        {
            return false;
        }
        sum += weight[i];
    }
    return sum > 0.0f;
}

void IkNumeric_Frames(const DH_Param_t *table, const float *q_deg, uint8_t n,
                      float (*frames)[4][4])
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

void IkNumeric_Jacobian(const float (*frames)[4][4], uint8_t n, float jac[6][IK_NUMERIC_MAX_JOINTS])
{
    const float (*tool)[4] = frames[n - 1U];

    for (unsigned int i = 0U; i < n; ++i)
    {
        const float (*f)[4] = frames[i];
        const float z[3] = {f[0][2], f[1][2], f[2][2]};
        const float r[3] = {(float)tool[0][3] - f[0][3],
                             (float)tool[1][3] - f[1][3],
                             (float)tool[2][3] - f[2][3]};

        jac[0][i] = z[1] * r[2] - z[2] * r[1];
        jac[1][i] = z[2] * r[0] - z[0] * r[2];
        jac[2][i] = z[0] * r[1] - z[1] * r[0];
        jac[3][i] = z[0];
        jac[4][i] = z[1];
        jac[5][i] = z[2];
    }
}

void IkNumeric_PoseError(const float current[4][4], const float desired[4][4], float e[6])
{
    for (unsigned int k = 0U; k < 3U; ++k)
    {
        e[k] = (float)desired[k][3] - current[k][3];
        e[k + 3U] = 0.0f;
    }
    for (unsigned int k = 0U; k < 3U; ++k)   /* 第 k 列：r_c × r_d */
    {
        const float c[3] = {current[0][k], current[1][k], current[2][k]};
        const float d[3] = {desired[0][k], desired[1][k], desired[2][k]};

        e[3] += 0.5f * (c[1] * d[2] - c[2] * d[1]);
        e[4] += 0.5f * (c[2] * d[0] - c[0] * d[2]);
        e[5] += 0.5f * (c[0] * d[1] - c[1] * d[0]);
    }
}

/* 自由关节集合上的加权阻尼解：dq_task = J̄e，J̄ = W⁻¹Jᵀ(J W⁻¹ Jᵀ + λ²I)⁻¹。
 * dq_null 是 z 在 J 零空间上的 W 加权投影：只有 n > 6 且全部关节自由时才有（用无阻尼伪逆求精确投影），否则为 0。
 * 不用带阻尼的 (I − J̄J)：J̄ 带阻尼时它不是投影，会把 z 漏进任务空间，远离参考构型时把任务项顶住。
 * 固定关节（is_free[i] = false）不参与，两个输出里对应位置为 0。 */
static bool Ik_SolveFreeSet(const float jac[6][IK_MAXN], uint8_t n, const float *w_inv,
                            const bool *is_free, const float e[6],
                            const float *z, float damping,
                            float *dq_task, float *dq_null)
{
    float a0[6][6];    /* J W⁻¹ Jᵀ，无阻尼，零空间投影用 */
    float a[6][6];     /* a0 + λ²I，任务项用 */
    float y[6];
    bool all_free = true;

    for (unsigned int r = 0U; r < 6U; ++r)
    {
        for (unsigned int c = 0U; c < 6U; ++c)
        {
            float sum = 0.0f;

            for (unsigned int i = 0U; i < n; ++i)
            {
                if (is_free[i])
                {
                    sum += w_inv[i] * jac[r][i] * jac[c][i];
                }
            }
            a0[r][c] = sum;
            a[r][c] = sum + (r == c ? damping * damping : 0.0f);
        }
    }
    if (!Ik_SolveSpd6(a, e, y))//求a0 + λ²I的逆
    {
        return false;
    }
    for (unsigned int i = 0U; i < n; ++i)
    {
        float task = 0.0f;

        all_free = all_free && is_free[i];
        dq_null[i] = 0.0f;
        if (!is_free[i])
        {
            dq_task[i] = 0.0f;
            continue;
        }
        for (unsigned int r = 0U; r < 6U; ++r)
        {
            task += jac[r][i] * y[r];
        }
        dq_task[i] = w_inv[i] * task;//计算出任务空间项的dq
    }
    //零空间项改善构型
    /* 零空间项：dq_null = z − W⁻¹Jᵀ(J W⁻¹ Jᵀ)⁻¹ J z。n = 6 或有关节被限位固定后只剩 6 个自由关节，没有冗余度，为 0；
     * 保护：近奇异时数值放大可能使 ‖dq_null‖_W > ‖z‖_W（W 加权投影不会放大），超过时按比例缩回 */
    if (n > KIN_TASK_DIM && all_free)
    {
        float jz[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        float u[6];

        for (unsigned int r = 0U; r < 6U; ++r)
        {
            for (unsigned int i = 0U; i < n; ++i)
            {
                jz[r] += jac[r][i] * z[i];
            }
        }
        if (Ik_SolveSpd6(a0, jz, u))//J W⁻¹ Jᵀ求逆
        {
            float null_sq = 0.0f;//零空间加权范数
            float z_sq = 0.0f;//参考构型范数

            for (unsigned int i = 0U; i < n; ++i)
            {
                float proj = 0.0f;

                for (unsigned int r = 0U; r < 6U; ++r)
                {
                    proj += jac[r][i] * u[r];
                }
                dq_null[i] = z[i] - w_inv[i] * proj;//z=k(qref-q)
                null_sq += dq_null[i] * dq_null[i] / w_inv[i];
                z_sq += z[i] * z[i] / w_inv[i];
            }
            if (null_sq > z_sq)//零空间算出来的范数大于参考构型的范数，不合理按比例缩小(为啥不舍弃)
            {
                const float shrink = sqrtf(z_sq / null_sq);

                for (unsigned int i = 0U; i < n; ++i)
                {
                    dq_null[i] *= shrink;
                }
            }
        }
    }
    return true;
}

void IkNumeric_Step(const DH_Param_t *table, uint8_t n, const float *q_deg, const float target[4][4],
                    const float *q_ref_deg, const float *weight,
                    const float *limit_min_deg, const float *limit_max_deg,
                    const IkNumericParam_t *param, IkNumericStep_t *out)
{
    float w_inv[IK_MAXN];//关节权重的逆
    float z[IK_MAXN];//零空间参考构型的增量
    float lo[IK_MAXN];//deltaq的下限
    float hi[IK_MAXN];//deltaq的上限
    float frames[IK_MAXN][4][4];//基座到连杆系的变换，重复了
    float jac[6][IK_MAXN];//雅可比
    float e[6];//末端位资误差

    memset(out, 0, sizeof(*out));
    if (table == NULL || q_deg == NULL || target == NULL || q_ref_deg == NULL || limit_min_deg == NULL ||
        limit_max_deg == NULL || !IkNumeric_IsValidJointCount(n) || !IkNumeric_IsValidParam(param) ||
        !IkNumeric_IsValidWeights(weight, n))
    {
        return;
    }
    for (unsigned int i = 0U; i < n; ++i)
    {
        const float q = q_deg[i];

        if (!isfinite(q) || !isfinite(q_ref_deg[i]) || !(limit_min_deg[i] < limit_max_deg[i]))
        {
            return;
        }
        w_inv[i] = 1.0f / Ik_Max((float)weight[i], param->weight_floor);
        z[i] = param->nullspace_gain * ((float)q_ref_deg[i] - q) * IK_DEG_TO_RAD;
        lo[i] = Ik_Min(0.0f, ((float)limit_min_deg[i] - q) * IK_DEG_TO_RAD);
        hi[i] = Ik_Max(0.0f, ((float)limit_max_deg[i] - q) * IK_DEG_TO_RAD);
    }

    IkNumeric_Frames(table, q_deg, n, frames);//冗余计算变换矩阵
    IkNumeric_Jacobian((const float (*)[4][4])frames, n, jac);//冗余计算雅可比
    IkNumeric_PoseError(frames[n - 1U], target, e);//计算位姿误差
    for (unsigned int r = 0U; r < 6U; ++r)
    {
        if (!isfinite(e[r]))
        {
            return;
        }
    }

    out->pos_err_m = Ik_Norm3(&e[0]);
    out->rot_err_rad = Ik_Norm3(&e[3]);
    out->converged = out->pos_err_m <= param->converged_pos_m && out->rot_err_rad <= param->converged_rot_rad;//收敛判据

    //单步误差限幅，
    {
        const float pos_scale = out->pos_err_m > param->max_pos_err_m ? param->max_pos_err_m / out->pos_err_m : 1.0f;
        const float rot_scale = out->rot_err_rad > param->max_rot_err_rad ?
                                 param->max_rot_err_rad / out->rot_err_rad : 1.0f;

        for (unsigned int r = 0U; r < 3U; ++r)
        {
            e[r] *= pos_scale;
            e[r + 3U] *= rot_scale * param->orientation_length_m;//比例系数
            for (unsigned int i = 0U; i < n; ++i)
            {
                jac[r + 3U][i] *= param->orientation_length_m;
            }
        }
    }

    /* 限位：越界的关节钳到边界并固定，它的贡献从误差里扣掉，剩下的关节重新解 */
    {
        bool is_free[IK_MAXN];//关节是否限位
        float fixed[IK_MAXN] = {0.0f};
        float dq_task[IK_MAXN] = {0.0f};//任务姿态增量
        float dq_null[IK_MAXN] = {0.0f};//零空间任务增量

        for (unsigned int i = 0U; i < n; ++i)
        {
            is_free[i] = true;
        }
        for (int pass = 0; pass <= param->max_limit_passes; ++pass)
        {
            float residual[6];//残差
            bool violated = false;
            bool any_free = false;

            memcpy(residual, e, sizeof(residual));
            for (unsigned int i = 0U; i < n; ++i)
            {
                if (!is_free[i])//到达限位后减去到达限位的关节的误差权重
                {
                    for (unsigned int r = 0U; r < 6U; ++r)
                    {
                        residual[r] -= jac[r][i] * fixed[i];
                    }
                }
            }//局部最优是否会使关节到达限位，并非最优解
            if (!Ik_SolveFreeSet(jac, n, w_inv, is_free, residual, z, param->damping, dq_task, dq_null))
            {
                return;
            }
            if (pass == param->max_limit_passes)
            {
                break;   /* 轮数用完：不再冻结，后面统一钳位 */
            }
            for (unsigned int i = 0U; i < n; ++i)
            {
                const float total = dq_task[i] + dq_null[i];

                if (!is_free[i])
                {
                    continue;
                }
                if (total < lo[i] || total > hi[i])
                {
                    is_free[i] = false;
                    fixed[i] = total < lo[i] ? lo[i] : hi[i];
                    out->limit_mask = (uint8_t)(out->limit_mask | (1U << i));
                    violated = true;
                }
                else
                {
                    any_free = true;
                }
            }
            if (!violated || !any_free)
            {
                if (violated)   /* 全部冻结：dq 就是各自的边界值 */
                {
                    memset(dq_task, 0, sizeof(dq_task));
                    memset(dq_null, 0, sizeof(dq_null));
                }
                break;
            }
        }
        for (unsigned int i = 0U; i < n; ++i)
        {
            if (!is_free[i])
            {
                dq_task[i] = fixed[i];
            }
        }

        /* 步长约束：任务项优先。任务项超步长时整体等比缩小（保持方向），零空间项只用剩下的余量 */
        {
            const float step = param->max_step_deg * IK_DEG_TO_RAD;
            float task_peak = 0.0f;
            float null_scale = 1.0f;

            for (unsigned int i = 0U; i < n; ++i)
            {
                task_peak = Ik_Max(task_peak, fabsf(dq_task[i]));
            }
            if (task_peak > step)
            {
                const float shrink = step / task_peak;

                for (unsigned int i = 0U; i < n; ++i)
                {
                    dq_task[i] *= shrink;
                }
                out->step_limited = true;
            }
            for (unsigned int i = 0U; i < n; ++i)
            {
                const float low = Ik_Max(-step, lo[i]);
                const float high = Ik_Min(step, hi[i]);

                if (dq_null[i] > 0.0f)
                {
                    null_scale = Ik_Min(null_scale, (high - dq_task[i]) / dq_null[i]);
                }
                else if (dq_null[i] < 0.0f)
                {
                    null_scale = Ik_Min(null_scale, (low - dq_task[i]) / dq_null[i]);
                }
            }
            null_scale = Ik_Max(0.0f, Ik_Min(1.0f, null_scale));

            for (unsigned int i = 0U; i < n; ++i)
            {
                const float dq = Ik_Max(lo[i], Ik_Min(hi[i], dq_task[i] + null_scale * dq_null[i]));

                out->dq_deg[i] = (float)(dq * IK_RAD_TO_DEG);
            }
        }
    }
    out->ok = true;
}
