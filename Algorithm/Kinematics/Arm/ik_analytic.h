#ifndef IK_ANALYTIC_H
#define IK_ANALYTIC_H

#include <stdbool.h>
#include <stdint.h>

#include "dh.h"
#include "kin_config.h"

/* 编译开关：关掉某个构型后，Arm 层不再编进它的调用和专属状态（算法文件本身照常编译） */
#ifndef ARM_IK_ENABLE_SRS7
#define ARM_IK_ENABLE_SRS7      1
#endif
#ifndef ARM_IK_ENABLE_ANALYTIC6
#define ARM_IK_ENABLE_ANALYTIC6 1
#endif

/* ====================== 共用数据结构 ======================
 * ik_analytic6.h / ik_srs7.h 会 include 本文件并使用这里的类型，所以本文件不能反向 include 它们。 */

/* 解析逆解（SRS7 / 六轴 PUMA）共用的数据结构，Arm 层只认这里的类型。 */
#define IK_ANALYTIC_MAX_JOINTS      7U
#define IK_ANALYTIC_BRANCH_COUNT    8U      /* 肩 / 肘 / 腕各二选一 */

/* 分支：三个符号各取 +1 / -1。编号 bit0 = 肩<0、bit1 = 肘<0、bit2 = 腕<0。
 * 六轴含义：肩 -1 = 肩后（X<0）；肘 -1 = d<0；腕 -1 = sin(t5)>0。 */
typedef struct {
    bool valid;
    int8_t shoulder;
    int8_t elbow;
    int8_t wrist;
} IkAnalyticBranch_t;

typedef enum {
    IK_ANALYTIC_OK = 0,
    IK_ANALYTIC_OUT_OF_REACH,
    IK_ANALYTIC_REF_DEGENERATE,     /* SRS7 参考平面退化 */
    IK_ANALYTIC_BAD_PARAM,
    IK_ANALYTIC_UNSUPPORTED,
    IK_ANALYTIC_OUT_OF_LIMIT        /* 8 组解都被关节限位筛掉 */
} IkAnalyticStatus_t;

/* 单个分支的求解结果。六轴只用 q_deg[0..5]。三个奇异标志：1 = 该处奇异，对应关节角取了约定值。
 * 肩：SRS7 为肩部三轴分解退化，六轴为腕心在 J0 轴上；
 * 肘：六轴为 |cos(d)| 接近 1（手臂伸直或折叠），SRS7 暂不判定，恒为 0；
 * 腕：腕部三轴分解退化。 */
typedef struct {
    IkAnalyticStatus_t status;
    float q_deg[IK_ANALYTIC_MAX_JOINTS];
    uint8_t shoulder_singular;
    uint8_t elbow_singular;
    uint8_t wrist_singular;
} IkAnalyticResult_t;

/* NONE:一般构型，只用数值解；SRS7:七轴 SRS7 构型；ANALYTIC6:PUMA 构型 */
typedef enum {
    IK_TOPO_NONE = 0,
    IK_TOPO_SRS7,
    IK_TOPO_ANALYTIC6
} IkTopology_t;

/* ====================== 通用求解流程的输入 / 输出 ====================== */

/* 由当前关节角检测出的奇异状态，1 = 接近奇异。目前只检测、上报，不做处理 */
typedef struct {
    uint8_t shoulder;
    uint8_t elbow;
    uint8_t wrist;
} IkAnalyticSingular_t;

/* 奇异检测阈值。传 NULL 用下面的默认值 */
#define IK_ANALYTIC_SING_ANGLE_DEG_DEFAULT  3.0f    /* pitch 距 0 / 180 小于它算接近奇异 */
#define IK_ANALYTIC_SING_RADIUS_M_DEFAULT   0.01f   /* 腕心距 J0 轴线小于它算肩奇异（仅六轴） */

typedef struct {
    float angle_deg;                /* 腕 / 肘（SRS7 还有肩）的接近奇异角度，deg，必须 > 0 */
    float radius_m;                 /* 六轴肩奇异：腕心到 J0 轴线的距离，m，必须 > 0 */
} IkAnalyticSingularParam_t;

/* 求解上下文：所有指针长度 >= joint_count，求解期间只读 */
typedef struct {
    IkTopology_t topology;
    const DH_Param_t *dh;
    uint8_t joint_count;            /* SRS7 = 7，ANALYTIC6 = 6 */
    const float *current_deg;       /* 当前多圈关节角（观测） */
    const float *abs_deg;           /* 当前单圈绝对角，用来把单圈限位映射到当前圈 */
    const float *limit_min_deg;     /* 单圈绝对下限 */
    const float *limit_max_deg;     /* 单圈绝对上限 */
    const float *weight;            /* 代价权重，NULL 表示全 1 */
    const IkAnalyticSingularParam_t *singular;  /* 奇异检测阈值，NULL 用默认值 */
} IkAnalyticContext_t;

/* 通用求解的最终选择 */
typedef struct {
    IkAnalyticStatus_t status;      /* 非 OK 时 q_deg 全 0 */
    float q_deg[IK_ANALYTIC_MAX_JOINTS];    /* 选中的解，多圈角，已在限位内 */
    IkAnalyticBranch_t branch;      /* 选中解所在分支 */
    IkAnalyticBranch_t current_branch;      /* 当前关节角所在分支 */
    float psi_deg;                  /* 实际使用的臂角（仅 SRS7 有意义，六轴为 0） */
    float cost;                     /* 选中解的代价：sum(w * dq^2) */
    uint8_t solved_count;           /* 8 组里解出来的数量 */
    uint8_t feasible_count;         /* 过限位之后剩下的数量 */
    IkAnalyticSingular_t current_singular;      /* 当前关节角附近是否奇异 */
    IkAnalyticSingular_t solution_singular;     /* 选中解本身的奇异标志 */
} IkAnalyticSolution_t;

/* 构型专属头文件 ik_analytic6.h / ik_srs7.h 依赖本文件的类型，所以这里不反向 include，
 * 需要它们的地方（ik_analytic.c、arm.h）自己 include */

#ifdef __cplusplus
extern "C" {
#endif

IkTopology_t IkAnalytic_Detect(const DH_Param_t *table, uint8_t n);
bool IkAnalytic_IsAvailable(IkTopology_t topology);

/* 分支和编号互转。无效分支返回 IK_ANALYTIC_BRANCH_COUNT */
uint8_t IkAnalytic_BranchIndex(const IkAnalyticBranch_t *branch);
void IkAnalytic_BranchFromIndex(uint8_t index, IkAnalyticBranch_t *branch);

/* 由当前关节角判断所在分支（按拓扑分发到六轴 / SRS7） */
bool IkAnalytic_ComputeBranch(IkTopology_t topology, const DH_Param_t *dh,
                              const float q_deg[], IkAnalyticBranch_t *out);

/* 由当前关节角检测奇异：
 *   六轴：腕 = 腕部 pitch(J4) 接近 0 / 180；肘 = 肘 pitch(d = t3 + psi) 接近 0 / 180；
 *         肩 = 腕心接近 J0 轴线。
 *   SRS7：肩 / 肘 / 腕 = J1 / J3 / J5 的 pitch 接近 0 / 180。 */
bool IkAnalytic_DetectSingular(IkTopology_t topology, const DH_Param_t *dh,
                               const float q_deg[], const IkAnalyticSingularParam_t *param,
                               IkAnalyticSingular_t *out);

/* 通用解析逆解：检查角度 -> 当前分支 -> 当前奇异检测 -> 按拓扑解 8 组 ->
 * 限位筛选 -> 权重代价选最优。target 为末端位姿（基座系，m，不含 TCP）。
 * psi_deg 仅 SRS7 用：NULL 表示沿用当前臂角；六轴忽略。
 * 选出解返回 true；否则返回 false，out->status 说明原因。 */
bool IkAnalytic_Solve(const IkAnalyticContext_t *ctx, const float target[4][4],
                      const float *psi_deg, IkAnalyticSolution_t *out);

#ifdef __cplusplus
}
#endif

#endif
