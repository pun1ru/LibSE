#ifndef IK_ANALYTIC6_H
#define IK_ANALYTIC6_H

#include <stdbool.h>
#include <stdint.h>

#include "dh.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 六轴解析逆解：接口占位。
 * 六轴构型（球腕 PUMA 型、非球腕等）尚未确定，所以这里只固定接口形状，函数体是空定义：
 *   - IkAnalytic6_IsSupported 恒为 false，调度层（ik_analytic.h）因此不会把六轴 DH 表判成解析可解；
 *   - Solve / ComputeBranch 恒返回不支持，调用方应回落数值逆解（ik_numeric.h）。
 * 构型确定后只需要在 ik_analytic6.c 里填实现，并按真实分支数改 IK_ANALYTIC6_BRANCH_COUNT，
 * 其他层（Arm / Host / 上位机）不用再改接口。 */
#define IK_ANALYTIC6_JOINTS         6U
#define IK_ANALYTIC6_BRANCH_COUNT   8U      /* 待定：球腕六轴通常是 8 组（肩/肘/腕各二选一） */

/* 从 DH 表提取的几何参数。构型确定前没有内容，仅占位 */
typedef struct {
    float a2_m;                                 /* 大臂长：DH[2].a */
    float a3_m;                                 /* 肘偏置：DH[3].a */
    float d4_m;                                 /* 小臂长：DH[3].d */
    float l_m;                                  /* 腕心到肘的距离 hypot(a3, d4) */
    float psi_rad;                              /* 肘偏角 atan2(d4, a3) */
    float theta_offset_rad[IK_ANALYTIC6_JOINTS];/* 各关节 theta 零位偏置 */
} IkAnalytic6Param_t;

typedef enum {
    IK_ANALYTIC6_OK = 0,
    IK_ANALYTIC6_OUT_OF_REACH,
    IK_ANALYTIC6_BAD_PARAM,
    IK_ANALYTIC6_UNSUPPORTED        /* 六轴解析解尚未实现 */
} IkAnalytic6Status_t;

typedef struct {
    IkAnalytic6Status_t status;
    float q_deg[IK_ANALYTIC6_JOINTS];
} IkAnalytic6Result_t;

/* DH 表是否属于本模块支持的六轴构型。当前恒为 false */
bool IkAnalytic6_IsSupported(const DH_Param_t table[IK_ANALYTIC6_JOINTS]);

/* 从 DH 表提取几何参数。当前恒返回 false，out 不写 */
bool IkAnalytic6_MakeParam(const DH_Param_t table[IK_ANALYTIC6_JOINTS], IkAnalytic6Param_t *out);

/* 由当前关节角判断所在分支编号 0..IK_ANALYTIC6_BRANCH_COUNT-1。当前恒返回 false，out 不写 */
bool IkAnalytic6_ComputeBranch(const DH_Param_t table[IK_ANALYTIC6_JOINTS],
                               const float q_deg[IK_ANALYTIC6_JOINTS], uint8_t *out_branch);

/* 给定末端位姿（基座系，m）和分支编号求六个关节角，不处理关节限位。当前恒返回 UNSUPPORTED，q_deg 全 0 */
void IkAnalytic6_Solve(const IkAnalytic6Param_t *param, const float target[4][4], uint8_t branch,
                       IkAnalytic6Result_t *out);

#ifdef __cplusplus
}
#endif

#endif
