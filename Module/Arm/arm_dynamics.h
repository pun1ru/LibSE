#ifndef ARM_DYNAMICS_H
#define ARM_DYNAMICS_H

#include <stdbool.h>
#include <stdint.h>

#include "dh.h"
#include "kin_config.h"
#include "tcp_force.h"

/* 六/七轴臂重力矩在线计算，tau_g = Y(q) * pi，推导见仓库根目录「重力补偿推导.md」「重力补偿符号约定与Yq说明.md」
 * 本文件只放纯算法：输入 DH 表、关节数 n、关节角（deg）、参数向量，输出各关节重力矩 N*m，不依赖 Arm_t / 电机 / FreeRTOS，
 * 所以同一份 C 源码可以直接在主机上编译，与上位机 Python 的 gravity_regressor() 逐点对拍
 *
 * 关节数 n 是运行期参数，范围 1..ARM_GRAVITY_MAX_DOF；内部工作区按 ARM_GRAVITY_MAX_DOF 开，只用前 n 项。
 *
 * 方向约定：输出就是 dU/dq，即关节为保持姿态必须输出的力矩；与电机指令是否同号由 ArmGravityParam_t.sign 决定，
 * 符号只在 Arm_GravityCommand 里乘一次，这里的函数一律不带符号
 *
 * 参数向量有两套，数值上等价（同一组 pi 投影到 beta 后在一般位形下误差为机器精度）：
 *   4n 维 pi  = [h1x h1y h1z m1, ... hnx hny hnz mn]，h = m*c，连杆下标 0..n-1 对应 J0..J(n-1)，用于核对已有辨识结果
 *   2(n-1) 维 beta = [h2x h2y h3x h3y ... hnx hny]，即连杆 1..n-1 各取 x、y 两项，对应 pi 的列 4i、4i+1（i = 1..n-1），
 *                    用于正式控制。七轴：28 维 pi、12 维 beta；六轴：24 维 pi、10 维 beta
 */
#define ARM_GRAVITY_MAX_DOF         KIN_MAX_JOINTS                  /* 工作区上限，等于算法层关节数上限 */
#define ARM_GRAVITY_PI_DIM_OF(n)    (4U * (uint32_t)(n))            /* n 关节的 pi 维数 */
#define ARM_GRAVITY_BETA_DIM_OF(n)  (2U * ((uint32_t)(n) - 1U))     /* n 关节的 beta 维数 */
#define ARM_GRAVITY_PI_DIM_MAX      ARM_GRAVITY_PI_DIM_OF(ARM_GRAVITY_MAX_DOF)      /* 28 */
#define ARM_GRAVITY_BETA_DIM_MAX    ARM_GRAVITY_BETA_DIM_OF(ARM_GRAVITY_MAX_DOF)    /* 12 */
#define ARM_GRAVITY_DEFAULT_G       9.81f   /* 与上位机 gravity_fit.py 的 G 保持一致，不要换成 9.80665 */
#define ARM_GRAVITY_ALL_JOINTS_OF(n) ((1U << (n)) - 1U)             /* joint_mask 全开 */

/* 七轴时 beta[k] 对应 pi 的哪一列（0 基），顺序即 beta 的顺序；任意 n 的规律都是 {4i, 4i+1}，i = 1..n-1 */
#define ARM_GRAVITY_BETA_SEL    {4U, 5U, 8U, 9U, 12U, 13U, 16U, 17U, 20U, 21U, 24U, 25U}

typedef struct {
    uint8_t enable;     /* 0：不计算，重力矩恒为 0，也不会有任何前馈输出 */
    uint8_t use_beta;   /* 1：用 beta（正式控制）；0：用 pi（核对用） */
    int8_t sign;        /* 重力前馈相对模型 dU/dq 的符号：+1 同号（默认）；-1 反号；0 按 +1 处理 */
    uint8_t joint_mask; /* bit i = 1：J_i 的前馈指令有效；0：该轴不补偿（torque_cmd 为 0，torque_model 仍计算）
                         * 注意结构体整体清零时为 0 = 全部不补偿，所以必须显式给 ARM_GRAVITY_ALL_JOINTS_OF(n) 或具体掩码 */
    float g;            /* 重力加速度 m/s^2，0 按 ARM_GRAVITY_DEFAULT_G 处理 */
    /* 参数表指针：默认指向 module_init.c 里的 const 表（在 Flash），要换成 RAM 里的表只改这里的指针
     * 表长度由 use_beta 和关节数 n 决定，NULL 时当作没有参数，不输出 */
    const float *pi;            /* ARM_GRAVITY_PI_DIM_OF(n) 个 */
    const float *beta;          /* ARM_GRAVITY_BETA_DIM_OF(n) 个 */
    /* 末端夹持负载：当作最后一个连杆坐标系里的点质量，夹爪 HELD 时由 Arm_GravityUpdate 叠加到 torque_model。
     * 夹爪自重已包含在 pi/beta 的拟合里，这里只填被夹物体 */
    float payload_mass_kg;      /* 负载质量 kg，<=0 不补偿 */
    float payload_com_m[3];     /* 负载质心在最后一个 DH 连杆坐标系下的位置 m（TCP 若有偏置要折算到这里） */
    /* 非竖直首轴：按 J0..Jn-1 排列的 2n 个基参数，非空时走腰部前置模型。 */
    const float *waist_beta;
} ArmGravityParam_t;

bool ArmDynamics_WaistGravity(const ArmGravityParam_t *param, const DH_Param_t *dh, uint8_t n,
                              const float *q_deg, const float base_z[4], bool held, float *tau);

/**
 * \brief pi 版本，按关节行直接累加，不生成 n x 4n 矩阵
 * \param[in]  dh     DH 表（改进 DH，n 行）
 * \param[in]  n      关节数，1..ARM_GRAVITY_MAX_DOF；超出范围时 tau 不写
 * \param[in]  q_deg  各关节角 deg，n 个，内部转 rad
 * \param[in]  pi     4n 维参数
 * \param[in]  g      重力加速度
 * \param[out] tau    各关节重力矩 N*m，n 个
 * \note   用到的中间量全部放在文件内 static 工作区（不占调用任务的栈），所以不可重入：
 *         只能在同一个任务里调用，不要在中断或第二个任务里再调
 */
void ArmDynamics_GravityTorquePi(const DH_Param_t *dh, uint8_t n, const float *q_deg, const float *pi,
                                 float g, float *tau);

/** \brief beta 版本（2(n-1) 维），参数含义、约束同 ArmDynamics_GravityTorquePi */
void ArmDynamics_GravityTorqueBeta(const DH_Param_t *dh, uint8_t n, const float *q_deg, const float *beta,
                                   float g, float *tau);

/**
 * \brief 按参数结构选 pi / beta 计算原始重力矩（不乘符号、不限幅）
 * \return true 正常；false：未使能 / 参数表为空 / n 越界 / 输入含 NaN 或 Inf，此时 tau 已清零（n 越界时无法清零，不写）
 */
bool ArmDynamics_GravityModel(const ArmGravityParam_t *param, const DH_Param_t *dh, uint8_t n,
                              const float *q_deg, float *tau);

/**
 * \brief 在 tau 上叠加末端点质量负载的重力矩（tau[j] += ...），不乘符号、不限幅
 * \param[in]     mass_kg  负载质量，<=0 或非有限时不叠加
 * \param[in]     com_m    负载质心在最后一个 DH 连杆坐标系下的位置 m，3 个
 * \note  等价于给连杆 n-1 的 pi 加上 [m*cx, m*cy, m*cz, m]；调用方需保证 q_deg 有限（ArmDynamics_GravityModel 返回 true）
 *        与 GravityTorquePi 共用静态工作区，同样不可重入
 */
void ArmDynamics_GravityPayloadAdd(const DH_Param_t *dh, uint8_t n, const float *q_deg, float mass_kg,
                                   const float com_m[3], float g, float *tau);

/**
 * \brief 模型力矩 -> 前馈指令：乘符号（只在这里乘一次），再按各关节力矩限幅截断
 * \param[in]  model  ArmDynamics_GravityModel 的输出，n 个
 * \param[in]  n      关节数
 * \param[in]  valid  ArmDynamics_GravityModel 的返回值，false 时全部输出 0
 * \param[in]  sign   <0 取 -1，其余取 +1
 * \param[in]  limit  各关节独立限幅 N*m，n 个；<=0 或 NaN 的关节输出 0
 *                    NULL 表示不做单轴预限幅，由调用方在叠加 PID 后统一做总力矩限幅
 * \param[in]  mask   joint_mask：bit i = 0 的关节输出 0
 * \param[out] cmd    前馈指令；model 里有 NaN/Inf 的关节也输出 0，不会把坏值带给电机
 */
void ArmDynamics_GravityCommand(const float *model, uint8_t n, bool valid, int8_t sign, const float *limit,
                                uint8_t mask, float *cmd);

/**
 * \brief TCP 系六维力 -> 各关节力矩（tau = J^T * w），具体算法在 tcp_force.h，按关节数分发到六轴 / 七轴
 * \param[in]  dh          DH 表（改进 DH，n 行）
 * \param[in]  n           关节数，6 或 7；七轴目前返回 TCP_FORCE_UNSUPPORTED，tau 清零
 * \param[in]  end_to_tcp  DH 末端到 TCP 的 4x4 变换，NULL 表示重合
 * \param[in]  q_deg       关节角 deg，n 个（用 observer.joint_deg，即关节空间角）
 * \param[in]  wrench_tcp  [Fx Fy Fz Mx My Mz]，TCP 系，N / N*m，含义是 TCP 要对外界施加的力
 * \param[out] tau         各关节力矩 N*m，n 个；口径同 ArmDynamics_GravityModel（dU/dq 口径，不乘符号、不限幅）
 * \note   与重力函数一样用 static 工作区，不可重入
 */
TcpForceStatus_t ArmDynamics_ExtForceTorque(const DH_Param_t *dh, uint8_t n, const float (*end_to_tcp)[4],
                                            const float *q_deg, const float wrench_tcp[TCP_FORCE_DIM],
                                            float *tau);

#endif
