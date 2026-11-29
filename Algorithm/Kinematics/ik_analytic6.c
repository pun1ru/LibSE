#include "ik_analytic6.h"

#include <string.h>

/* 六轴解析逆解的空定义，见 ik_analytic6.h。构型确定后在这里实现 */

bool IkAnalytic6_IsSupported(const DH_Param_t table[IK_ANALYTIC6_JOINTS])
{
    (void)table;
    return false;
}

bool IkAnalytic6_MakeParam(const DH_Param_t table[IK_ANALYTIC6_JOINTS], IkAnalytic6Param_t *out)
{
    (void)table;
    (void)out;
    return false;
}

bool IkAnalytic6_ComputeBranch(const DH_Param_t table[IK_ANALYTIC6_JOINTS],
                               const float q_deg[IK_ANALYTIC6_JOINTS], uint8_t *out_branch)
{
    (void)table;
    (void)q_deg;
    (void)out_branch;
    return false;
}

void IkAnalytic6_Solve(const IkAnalytic6Param_t *param, const float target[4][4], uint8_t branch,
                       IkAnalytic6Result_t *out)
{
    (void)param;
    (void)target;
    (void)branch;
    if (out != NULL)
    {
        memset(out, 0, sizeof(*out));
        out->status = IK_ANALYTIC6_UNSUPPORTED;
    }
}
