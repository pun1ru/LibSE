#ifndef IK_ANALYTIC6_H
#define IK_ANALYTIC6_H

#include <stdbool.h>
#include <stdint.h>

#include "dh.h"
#include "ik_analytic.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 六轴球腕 PUMA 型解析逆解（改进 DH，腕心解耦），实现见 ik_analytic6.c。
 * 分支、状态、结果和奇异标志与 SRS7 共用 ik_analytic.h 里的类型；
 * 六轴没有臂角。 */
#define IK_ANALYTIC6_JOINTS         6U
#define IK_ANALYTIC6_BRANCH_COUNT   IK_ANALYTIC_BRANCH_COUNT   /* 肩 / 肘 / 腕各二选一，共 8 组 */

/* 从 DH 表提取的几何参数 */
typedef struct {
    float a2_m;                                 /* 大臂长：DH[2].a */
    float a3_m;                                 /* 肘偏置：DH[3].a */
    float d4_m;                                 /* 小臂长：DH[3].d */
    float l_m;                                  /* 腕心到肘的距离 hypot(a3, d4) */
    float psi_rad;                              /* 肘偏角 atan2(d4, a3) */
    float theta_offset_rad[IK_ANALYTIC6_JOINTS];/* 各关节 theta 零位偏置 */
} IkAnalytic6Param_t;

/* 旧名字别名 */
typedef IkAnalyticStatus_t IkAnalytic6Status_t;
typedef IkAnalyticResult_t IkAnalytic6Result_t;
#define IK_ANALYTIC6_OK             IK_ANALYTIC_OK
#define IK_ANALYTIC6_OUT_OF_REACH   IK_ANALYTIC_OUT_OF_REACH
#define IK_ANALYTIC6_BAD_PARAM      IK_ANALYTIC_BAD_PARAM
#define IK_ANALYTIC6_UNSUPPORTED    IK_ANALYTIC_UNSUPPORTED

/* DH 表是否属于本模块支持的六轴构型 */
bool IkAnalytic6_IsSupported(const DH_Param_t table[IK_ANALYTIC6_JOINTS]);

/* 从 DH 表提取几何参数，不是支持的构型返回 false，out 不写 */
bool IkAnalytic6_MakeParam(const DH_Param_t table[IK_ANALYTIC6_JOINTS], IkAnalytic6Param_t *out);

/* 由当前关节角判断所在分支，写 valid = true 的分支 */
bool IkAnalytic6_ComputeBranch(const DH_Param_t table[IK_ANALYTIC6_JOINTS],
                               const float q_deg[IK_ANALYTIC6_JOINTS], IkAnalyticBranch_t *out_branch);

/* 给定末端位姿（基座系，m，不含 TCP）和分支求六个关节角，不处理关节限位。
 * 失败时 status 非 OK，q_deg 全 0 */
void IkAnalytic6_Solve(const IkAnalytic6Param_t *param, const float target[4][4],
                       const IkAnalyticBranch_t *branch, float hold_j0_deg, float hold_j3_deg, float shoulder_radius_m,
                       float wrist_angle_deg, IkAnalyticResult_t *out);

#ifdef __cplusplus
}
#endif

#endif
