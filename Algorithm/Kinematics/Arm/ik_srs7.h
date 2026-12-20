#ifndef IK_SRS7_H
#define IK_SRS7_H

#include <stdbool.h>
#include <stdint.h>

#include "dh.h"
#include "ik_analytic.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IK_SRS7_JOINTS       7U
#define IK_SRS7_BRANCH_COUNT 8U

/* S-R-S seven-axis geometry extracted from the configured modified-DH table. */
typedef struct {
    float shoulder_m[3];
    float upper_arm_m;
    float elbow_offset_m;
    float forearm_m;
    float tool_m;
    float theta_offset_rad[IK_SRS7_JOINTS];
} IkSrs7Param_t;

/* 分支 / 状态 / 结果已搬到 ik_analytic.h，这里只留旧名字做别名，原有调用和测试不用改 */
typedef IkAnalyticBranch_t IkSrs7Branch_t;
typedef IkAnalyticStatus_t IkSrs7Status_t;
typedef IkAnalyticResult_t IkSrs7Result_t;
#define IK_SRS7_OK              IK_ANALYTIC_OK
#define IK_SRS7_OUT_OF_REACH    IK_ANALYTIC_OUT_OF_REACH
#define IK_SRS7_REF_DEGENERATE  IK_ANALYTIC_REF_DEGENERATE
#define IK_SRS7_BAD_PARAM       IK_ANALYTIC_BAD_PARAM

bool IkSrs7_MakeSrsParam(const DH_Param_t table[IK_SRS7_JOINTS],
                             IkSrs7Param_t *out);
bool IkSrs7_ComputeBranch(const DH_Param_t table[IK_SRS7_JOINTS],
                              const float q_deg[IK_SRS7_JOINTS],
                              IkSrs7Branch_t *out);
uint8_t IkSrs7_BranchIndex(const IkSrs7Branch_t *branch);
void IkSrs7_BranchFromIndex(uint8_t index, IkSrs7Branch_t *branch);

/* target is frame 7 in the base frame, with rotations relative to the configured
 * DH zero and translations in metres. This function does not apply joint limits. */
void IkSrs7_Solve(const IkSrs7Param_t *param,
                      const float target[4][4],
                      const IkSrs7Branch_t *branch,
                      float psi_deg,
                      IkSrs7Result_t *out);

void IkSrs7_SolveAllBranches(const IkSrs7Param_t *param,
                                 const float target[4][4],
                                 float psi_deg,
                                 IkSrs7Result_t out[IK_SRS7_BRANCH_COUNT]);

/* Current arm angle psi relative to the reference arm plane. */
bool IkSrs7_ComputeArmAngle(const DH_Param_t table[IK_SRS7_JOINTS],
                                const IkSrs7Param_t *param,
                                const float q_deg[IK_SRS7_JOINTS],
                                float *psi_deg);

#ifdef __cplusplus
}
#endif

#endif
