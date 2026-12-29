#ifndef ARM_H
#define ARM_H

#include <stdbool.h>
#include <stdint.h>

#include "CAN_driver.h"
#include "Motor.h"
#include "arm_dynamics.h"
#include "arm_auto1_fit.h"
#include "dh.h"
#include "ik_analytic.h"
#include "ik_analytic6.h"
#include "ik_srs7.h"
#include "kin_config.h"
#include "ik_numeric.h"
#include "pid.h"
#include "traj_cartesian.h"
#include "traj_joint.h"
#define ARM_MAX_JOINTS    KIN_MAX_JOINTS    /* 7 */
#define ARM_MIN_JOINTS    KIN_MIN_JOINTS    /* 6 */
#define ARM_VECTOR_DIM    3U    /* 位置、欧拉角的分量数 */
#define ARM_OMEGA_DIFF_CYCLES  10U
//重力前馈开关 0为只计算不输出，1为输出
#ifndef ARM_GRAVITY_OUTPUT
#define ARM_GRAVITY_OUTPUT  1
#ifndef ARM_AUTO1_GRAVITY_ONLY
#define ARM_AUTO1_GRAVITY_ONLY 1
#endif
#endif
//摩擦前馈开关 0为只计算不输出，1为输出
#ifndef ARM_FRICTION_OUTPUT
#define ARM_FRICTION_OUTPUT  1
#endif
//TCP 目标力前馈开关 0为只计算不输出，1为输出
#ifndef ARM_EXTFORCE_OUTPUT
#define ARM_EXTFORCE_OUTPUT  1
#endif

/*--------------------------------------状态机--------------------------------------*/
typedef enum {
    ARM_ROLE_MASTER = 0,    //自定义控制器
    ARM_ROLE_SERVANT        //大臂
} ArmRole_t;

typedef enum {
    ARM_PROTECTED = 0,  //保护
    ARM_ENABLE,         //使能 重力补偿+对齐当前关节角
    ARM_FEEDBACK,       //只读反馈 无输出
    ARM_MASTER,         //主机 遥操从机
    ARM_AUTO,           //从机自动 用来跑逆解
    ARM_SERVANT,        //从机 接收主机遥控
    ARM_HOST,           //上位机模式
    ARM_IK,             //IK模式 用来测试IK，输入位姿
    ARM_POS_TEST = 8,   //角度测试模式 测试关节角闭环
    ARM_TRAJ,           //关节规划测试 测试轨迹规划
    ARM_TRAJ_CART,      //笛卡尔轨迹规划调试 默认位置直线姿态SLERP插值
    ARM_SPD_TEST,       //速度测试模式 被测关节匀速转动，用于摩擦辨识，其余关节角度环保持
    ARM_FORCE_TEST,     //力矩测试模式 关节开环，CH1/CH2/CH3 控制 TCP 系 X/Y/Z 轴输出力矩
    ARM_AUTO1,          //auto 调试 1（目前行为同 ARM_ENABLE：重力补偿+对齐当前关节角，待填具体逻辑）
    ARM_AUTO2,          //auto 调试 2（同上）
    ARM_AUTO3,          //auto 调试 3（同上）
    ARM_PRE_ENABLE      //预使能：先把腰电机控制到目标角度，误差小于 ARM_WAIST_ARRIVE_DEG 后自动进入 ARM_ENABLE
} ArmState_t;

/* pre_enable -> enable 的腰电机角度误差门限（deg） */
#define ARM_WAIST_ARRIVE_DEG           3.0f

//遥控器要改成归一化 待办
#define ARM_TEST_CH1_DEADBAND             20
#define ARM_TEST_TARGET_MAX_STEP_DEG      0.04f
#define ARM_TEST_CH4_SWITCH_THRESHOLD     500
#define ARM_TEST_CH4_RELEASE_THRESHOLD    300

/* ARM_SPD_TEST：CH1 超过阈值进入速度闭环（正负对应正反转），回到阈值内只剩重力前馈；CH4 边沿循环切换被测关节。
 * 被测关节距离限位不足 LIMIT_MARGIN_DEG 且仍朝限位方向推杆时，速度环退出，改为在当前电机角上角度环保持。 */
#define ARM_SPD_TEST_CH1_THRESHOLD        300
#define ARM_SPD_TEST_LIMIT_MARGIN_DEG     2.0f

/* ARM_FORCE_TEST：全部关节开环（只有重力 / 摩擦 / TCP 目标力前馈，没有角度环）。
 * CH1 / CH2 / CH3 分别对应 TCP 系 X / Y / Z 轴的力矩（CH4 触发夹爪），摇杆超过阈值输出 ±ARM_FORCE_TEST_TORQUE_NM，回到阈值内输出 0。
 * 正方向就是 TCP 系三个轴的正方向。任一关节距限位不足 LIMIT_MARGIN_DEG 且仍被往限位方向推时，目标力清零并锁住，摇杆全部回中才解锁。 */
#define ARM_FORCE_TEST_CH_THRESHOLD       300
#define ARM_FORCE_TEST_TORQUE_NM          0.5f
#define ARM_FORCE_TEST_LIMIT_MARGIN_DEG   2.0f

/* ARM_AUTO1 前馈力：沿 AUTO1 估计的 core_z 正方向的力幅值（N），经 TCP 目标力映射到关节力矩，叠加在重力前馈 + PD 之上 */
#ifndef ARM_AUTO1_FF_FORCE_N
#define ARM_AUTO1_FF_FORCE_N              3.0f
#endif

/* ARM_IK 遥控器输入：满杆速度 0.05 m/s、5 deg/s，按 2 ms 周期折算为单周期步长。
 * 定位模式 CH1=x、CH2=y、CH3=z；姿态模式 CH0=roll、CH3=pitch、CH2=yaw。 */
#define ARM_IK_RC_POS_STEP_M              0.0001f
#define ARM_IK_RC_ROT_STEP_DEG            0.01f
#define ARM_IK_RC_PITCH_LIMIT_DEG         89.0f

//host状态
typedef enum {
    ARM_HOST_TARGET_OK = 0,
    ARM_HOST_TARGET_WRONG_STATE,
    ARM_HOST_TARGET_BAD_TARGET
} ArmHostTargetResult_t;

//IK选择
typedef enum {
    ARM_IK_TYPE_NUMERIC = 0,
    ARM_IK_TYPE_ANALYTIC
} ArmIkType_t;

typedef enum {
    ARM_J0 = 0,
    ARM_J1,
    ARM_J2,
    ARM_J3,
    ARM_J4,
    ARM_J5,
    ARM_J6
} ArmJoint_t;

/*--------------------------------------对象与构造参数--------------------------------------*/
/* 初始化参数按依赖从底到顶分层：外设 -> 电机 -> 状态 -> 参数，没有的层不写 */
/*--------------------------------------外设层--------------------------------------*/
typedef struct {
    CanInstance_t *can[ARM_MAX_JOINTS];    /* 第 i 个关节所在的 CAN，模块在初始化里把电机反馈绑上去 */
} ArmPeriph_t;

/*--------------------------------------电机层--------------------------------------*/
typedef struct {
    Motor_t *joint[ARM_MAX_JOINTS];        /* 下标即 ArmJoint_t，同一个 RM 电机组的电机不能重复发组指令 */
    Motor_t *waist_motor;                  /* 腰部电机，可选，可为 NULL */
    Motor_t *tcp_motor;                    /* TCP（末端）电机，可选，可为 NULL */
} ArmMotor_t;

/*--------------------------------------状态层--------------------------------------*/
typedef struct {
    ArmRole_t role;             /* 初始化前定下，之后不得修改 */
    ArmState_t init_state;      /* 必须属于 role 的状态集 */
} ArmStateInit_t;

/*--------------------------------------参数层--------------------------------------*/
typedef enum {
    ARM_ANGLE_MULTI_TURN = 0, /* 未指定时兼容旧工程 */
    ARM_ANGLE_PHYSICAL        /* 用小于一圈的机械区间唯一解析 */
} ArmAngleMode_t;

typedef struct {
    float min_deg;
    float max_deg;
    float max_vel_dps;      /* 目标变化率上限及电机超速制动阈值（deg/s）；<= 0 表示不限速 */
    ArmAngleMode_t angle_mode;
    bool fixed_multi_limits;    /* 多圈模式使用固定限位，不随使能位置移圈 */
} ArmJointLimit_t;

typedef struct {
    float kp;
    float ki;
    float kd;
    float d_alpha;//d项滤波 0为不滤波
    float sum_error_max;
    float output_max;//pid限幅
    float torque_max; // 纯力矩限幅，独立于位置 PID output_max
} ArmJointGain_t;

typedef struct {
    ArmIkType_t type;           /* 初始化时选择的逆解策略：解析 / 数值（默认 0 = 数值）。构型没有解析解时 Arm_Init 回落到数值 */
    IkNumericParam_t numeric;
    float weight[ARM_MAX_JOINTS];//weight依赖关节数量，不放ikparam里
    IkAnalyticSingularParam_t singular;  /* 解析逆解的奇异检测阈值：angle_deg 接近奇异角度，radius_m 六轴肩奇异半径；必须 > 0 */
} ArmIkParam_t;

/* AUTO3：沿翻转后的 -X 定圆心，绕翻转后的 Z 旋转。 */
typedef struct {
    float radius_m;
    float rate_dps;         /* CH1 满杆时绕杆轴的角速度 */
    float max_pos_err_m;    /* 位置误差超过该值时暂停继续推进圆周角（只允许往回退） */
} ArmAuto3Param_t;

/* AUTO2：入口 TCP 到圆心的固定偏移，分量在核心 XZ 平面内，转轴 -Y。 */
typedef struct {
    float center_x_m;
    float center_z_m;
    float rate_dps;         /* CH1 满杆时的圆周角速度 */
    float max_pos_err_m;    /* 位置误差超过该值时暂停推进圆周角 */
} ArmAuto2Param_t;

/* ARM_AUTO1：科技核心初始对准 + 沿科技核心 z 轴直线探测（见 arm_auto.c 顶部设计说明）。
 * core_x 入口锁存 = 当时 TCP_Z；z0 为入口在重力轴/core_x 平面内算出的 core_z 初始方向；
 * 反馈 TCP 三维拟合决定推进方向，入口 TCP_Z 只用于姿态保持。
 */
typedef struct {
    float rate_mps;          /* CH1 满杆时沿 core_z 正方向的指令线速度（只有这一个方向能动） */
    float sample_step_m;     /* 反馈位移的采样间距 */
    float min_travel_m;      /* 位移小于该值时方向观测太不可靠，跳过本周期的角度更新 */
    float max_pos_err_m;     /* 仅限制 IK 内部残差，不限制阻抗跟踪误差 */
    float ff_force_n;        /* CH1 推进时沿 core_z 正方向的前馈力（N），<=0 回退到 ARM_AUTO1_FF_FORCE_N */
} ArmAuto1Param_t;

/* 轨迹规划参数，ARM_TRAJ / ARM_TRAJ_CART 共用 */
typedef struct {
    float duration_s;                       /* ARM_TRAJ 最小总耗时 T（秒），所有关节共用；峰值速度 = 1.5 * 该关节位移 / T，必须 > 0。
                                             * 实际 T = max(该值, 各关节 1.5 * |位移| / limit[].max_vel_dps)，只对关节规划生效 */
    float cycle_s;                          /* ARM_TRAJ 每次更新推进的时间（秒），必须与 Arm 任务周期一致，必须 > 0 */
    float end_abs_deg[ARM_MAX_JOINTS];      /* ARM_TRAJ / ARM_TRAJ_CART 的测试终点，按 J0..J(n-1) 顺序，单位 deg，
                                             * 按单圈绝对角解释；映射到当前圈 = 当前多圈角 + (终点绝对角 - 当前绝对角)。
                                             * 笛卡尔终点位姿由它按 DH 表正解得到 */
} ArmTrajParam_t;


/* 夹爪参数（tcp_motor），力矩口径 N*m，在 module_init.c 里配置；结构体整体清零时各时间为 0，状态机不会动作 */
/* 腰电机（waist_motor，位置速度模式）：pre_enable 阶段运动到 target_deg，
 * 到位后进入 enable 并继续保持同一目标 */
typedef struct {
    float target_deg;           /* 目标角度，deg（电机原生角度坐标） */
    float speed_dps;            /* 位置速度模式速度上限，deg/s */
} ArmWaistParam_t;

typedef struct {
    float grasp_torque_nm;      /* 抓取中目标力矩（正） */
    float hold_torque_nm;       /* 抓取成功后的保持力矩（正） */
    float release_torque_nm;    /* 松开力矩幅值，实际输出 -release_torque_nm */
    float stall_speed_dps;      /* 目标（堵转）速度阈值，|omega| 小于它算堵转，deg/s */
    float range_min_deg;        /* 目标区间：夹爪电机多圈角下限，deg */
    float range_max_deg;        /* 目标区间上限，deg */
    float stall_time_s;         /* 持续时间：堵转（或丢失）需持续多久才判定 */
    float grasp_timeout_s;      /* 抓取中最长等待时间，超时回松开 */
    float cycle_s;              /* 状态机更新周期，必须与 Arm 任务周期一致 */
} ArmGripperParam_t;

/* 摩擦补偿参数：tau = Fc * SignSmooth(omega, smooth) + Fv * omega，omega 取电机角速度（与 ctrl->output 同方向）
 * 辨识口径见 Host/logs/friction_fit：Fc 单位 N*m，Fv 单位 N*m/(deg/s)
 * 注意结构体整体清零时 joint_mask = 0 = 全部不补偿 */
typedef struct {
    uint8_t enable;                             /* 0：不计算，摩擦力矩恒为 0 */
    uint8_t joint_mask;                         /* bit i = 1：J_i 叠加摩擦前馈 */
    float coulomb_nm[ARM_MAX_JOINTS];           /* 库仑摩擦系数 Fc，N*m */
    float viscous_nm_per_dps[ARM_MAX_JOINTS];   /* 粘滞摩擦系数 Fv，N*m/(deg/s) */
    float smooth_dps[ARM_MAX_JOINTS];           /* 平滑 sign 的过渡宽度 eps，deg/s；<=0 退化为硬符号 */
    float speed_filter_alpha[ARM_MAX_JOINTS];   /* 速度一阶低通旧值权重 [0,1)；0 表示不滤波 */
} ArmFrictionParam_t;

//direction与Motor_t.inverse ：direction只管观测角的正负，inverse 只管力矩指令的正负
//好像可以综合电机编码器和力矩方向应该固定的
typedef struct {
    uint8_t joint_count;                    //关节数量
    bool use_differential;                  // true: q6 = q5 + q6 (1-based motors)
    DH_Param_t dh[ARM_MAX_JOINTS];          //dh参数表
    float end_to_tcp[4][4];                 //末端到tcp的变换矩阵
    uint16_t zero_point[ARM_MAX_JOINTS];    //软件零点
    int8_t direction[ARM_MAX_JOINTS];       //direction 定义的关节正方向和编码器计数方向的关系
    ArmJointLimit_t limit[ARM_MAX_JOINTS];  //单圈绝对限位
    ArmJointGain_t speed_limit_gain[ARM_MAX_JOINTS]; /* 超速制动 PID，计入纯力矩通道 */
    ArmJointGain_t speed_gain[ARM_MAX_JOINTS]; //速度环pid参数，deg/s -> N*m；末项不用，输出计入纯力矩通道
    float speed_target_dps[ARM_MAX_JOINTS]; //ARM_SPD_TEST 匀速目标幅值 deg/s，方向由 CH1 正负决定
    bool native_mit;
    bool mit_track_velocity;
    struct { float kp, kd, position_max, torque_max; } mit_gain[ARM_MAX_JOINTS];
    ArmJointGain_t gain[ARM_MAX_JOINTS];    //pid参数
    ArmFrictionParam_t friction;            //摩擦补偿参数
    ArmGripperParam_t gripper;              //夹爪状态机参数
    ArmWaistParam_t waist;                  //腰电机 pre_enable/保持目标
    DH_Param_t waist_dh;                    //腰电机改进 DH 前置变换（θ = 腰观测角）
    float force_test_torque_nm;             //ARM_FORCE_TEST 单轴输出力矩幅值 N*m（X/Y/Z 共用），<=0 回退到 ARM_FORCE_TEST_TORQUE_NM
    ArmGravityParam_t gravity;              //重力补偿参数
    ArmAuto3Param_t auto3;                  //ARM_AUTO3 绕杆圆周参数
    ArmAuto2Param_t auto2;                  //ARM_AUTO2 圆周参数
    ArmAuto1Param_t auto1;                  //ARM_AUTO1 科技核心初始对准参数
    ArmIkParam_t ik;                        //IK参数
    ArmTrajParam_t traj;                    //轨迹规划参数
} ArmParam_t;

typedef struct {
    ArmPeriph_t periph;
    ArmMotor_t motor;
    ArmStateInit_t state;
    ArmParam_t param;
} ArmConfig_t;

/*--------------------------------------观测--------------------------------------*/
typedef struct {
    float motor_deg[ARM_MAX_JOINTS];                   /* 多圈电机角（差速前），方向已按 ArmParam_t.direction 折算，PID 反馈用 */
    float joint_deg[ARM_MAX_JOINTS];                   /* 多圈关节角，方向已按 ArmParam_t.direction 折算；差速腕下 J5 = 电机 J4 + 电机 J5 */
    float joint_abs_deg[ARM_MAX_JOINTS];               /* 限位参考系角度；固定物理限位时等于 joint_deg */
    float end_to_base[4][4];                            /* DH 末端到基座的齐次变换，仅供底层 IK 换算 */
    float tcp_to_base[4][4];                            /* TCP 到基座的齐次变换*/
    float tcp_position_m[ARM_VECTOR_DIM];               /* TCP 在基座系下的位置 [x, y, z] */
    float tcp_euler_deg[ARM_VECTOR_DIM];                /* TCP 姿态 [roll, pitch, yaw]，Z-Y-X 顺序 */
    float motor_omega_dps[ARM_MAX_JOINTS];             /* 电机多圈角 10 周期差分后低通速度，deg/s，方向与 motor_deg 一致 */
    float joint_omega_dps[ARM_MAX_JOINTS];             /* 关节角速度，差速腕已按 J5 = J4 + J5 合成 */
    float waist_deg;                                    /* 腰电机观测角，方向与 Motor_Direction 折算，DH 前置 θ */
    uint8_t waist_valid;
} ArmObserver_t;

/*--------------------------------------控制层--------------------------------------*/
/* 每关节一个角度环。误差直接用目标减观测，不做最短路径折叠：
 * 限位区间连续且整段落在 (-180, 180] 内、不跨 ±180，直接相减就是区间内的那条路；
 * 折叠会让跨度超过 180 的关节走 ±180 那侧的禁行区 */
typedef struct {
    PIDStruct pid;          /* 角度环 PID 状态 */
    float target_deg;       /* 多圈关节目标角，使能时持续跟踪观测并限制在入场锁存区间 */
    bool mit_active;        /* 本周期由驱动器闭合位置环 */
    float mit_position_rad; /* 原始协议坐标 */
    float mit_target_dps;   /* 限速后的目标速度 */
    float motor_target_deg; /* 多圈电机目标角，由 Arm_JointTargetToMotor 从 target_cmd_deg 换算，PID 与位置指令用 */
    float limit_min_deg;    /* 进使能时锁存的多圈下限 */
    float limit_max_deg;    /* 进使能时锁存的多圈上限 */
    float output;           /* 角度环输出，力矩口径 N*m */
    PIDStruct speed_limit_pid; /* 独立制动环，限速范围内清零 */
    PIDStruct spd_pid;      /* 速度环 PID 状态，仅 ARM_SPD_TEST 使用，deg/s -> N*m */
    float speed_target_dps; /* 速度环目标 deg/s（电机方向），非速度环关节为 0 */
    float target_cmd_deg;   /* 经单周期关节转速限制后真正下发到电机链路的目标角 */
} ArmJointCtrl_t;

/* 重力补偿运行状态，每个 Arm_Run 在正运动学之后刷新
 * model_valid 为 0 时（未使能 / 无参数表 / 关节角含 NaN）torque_model 与 torque_cmd 一律为 0 */
typedef struct {
    float torque_model[ARM_MAX_JOINTS];    /* 模型原始输出 dU/dq，N*m，不带符号、不限幅，供观察和对拍 */
    float torque_cmd[ARM_MAX_JOINTS];      /* sign 之后的重力前馈，不做单轴预限幅；计入纯力矩通道 */
    uint8_t model_valid;
    uint8_t output_active;                  /* 本周期是否真的把 torque_cmd 加进了输出，0 = 只计算没输出 */
} ArmGravityState_t;

/* 摩擦补偿运行状态，每个 Arm_Run 刷新，与重力前馈同样的叠加逻辑（共享纯力矩限幅） */
typedef struct {
    float torque_cmd[ARM_MAX_JOINTS];   /* 摩擦前馈力矩 N*m，已按 joint_mask 屏蔽；未使能 / 非有限值时为 0 */
    uint8_t output_active;              /* 本周期是否真的把 torque_cmd 加进了输出，0 = 只计算没输出 */
} ArmFrictionState_t;

/* TCP 目标力前馈：上层写 TCP 系六维目标力 wrench_tcp，Arm_ExtForceUpdate 经雅克比转成关节力矩 torque_cmd，
 * 与重力、摩擦共享纯力矩限幅。
 * enable 为 0 或映射失败时 torque_cmd 一律为 0，不会残留上一周期的值 */
typedef struct {
    float wrench_tcp[TCP_FORCE_DIM];        /* 目标六维力 [Fx Fy Fz Mx My Mz]，TCP 系，N / N*m，TCP 要对外界施加的力 */
    float torque_joint[ARM_MAX_JOINTS];     /* 关节空间力矩 N*m（tau = J^T * w），正方向 = 关节角增大方向，观察和限位保护用 */
    float torque_cmd[ARM_MAX_JOINTS];       /* 电机空间力矩 N*m：差速腕下 J4 位置 = tau_J4 + tau_J5，其余同 torque_joint；不乘任何符号、不单独限幅 */
    uint8_t enable;                         /* Arm_SetTcpWrench 置 1，Arm_ExtForceClear 清 0 */
    uint8_t valid;                          /* 本周期映射成功 */
    uint8_t status;                         /* 最近一次 TcpForceStatus_t */
    uint8_t output_active;                  /* 本周期是否真的把 torque_cmd 加进了输出，0 = 只计算没输出 */
} ArmExtForceState_t;

/* 每关节多圈角差速状态；每满 ARM_OMEGA_DIFF_CYCLES 个控制周期更新一次速度 */
typedef struct {
    float last_deg;
    float filtered_omega_dps;
    uint8_t count;
    uint8_t ready;
    uint8_t filter_ready;
} ArmOmegaDiffState_t;

/* 逆解运行状态。NUMERIC 每周期推进一个微分步；ANALYTIC 在设置目标时一次求出全部关节角。
 * 单关节目标、切换状态、停止 HOST 控制都会把 active 清零。 */
typedef struct {
    uint8_t active;
    uint8_t limit_mask;             //到达限位标志
    uint8_t step_limited;           /* 上一步的步长约束起了作用 */
    uint8_t converged;              //收敛标志
    uint8_t stalled;                //无法到达标志
    uint16_t stall_cycles;          //计数器
    float pos_err_m;                /* 上一步的位置误差 */
    float rot_err_deg;              /* 上一步的姿态误差 */
    float target[4][4];             /* 末端目标位姿，基座系 */
    float weight[ARM_MAX_JOINTS];   //临时权重接口
    float reference_deg[ARM_MAX_JOINTS];  //零空间参考构型接口
    /* 解析逆解状态：SRS7 / 六轴共用的部分 */
    IkAnalyticBranch_t analytic_branch;     /* 当前锁存的分支 */
    IkAnalyticStatus_t analytic_status;     /* 最近一次求解状态 */
    uint8_t analytic_shoulder_singular;
    uint8_t analytic_elbow_singular;
    uint8_t analytic_wrist_singular;
#if ARM_IK_ENABLE_SRS7
    float analytic_psi_deg;                 /* SRS7 独有：臂角 */
#endif
    uint8_t analytic_valid;
} ArmIkState_t;

/* 使能与 HOST 控制状态 */
typedef struct {
    uint8_t ctrl_align_pending; /* 进入非保护态后第一次控制前，把目标对齐观测并清 PID */
    uint8_t host_align_pending; /* 进入 HOST 后第一次控制前，锁存限位并把目标对齐观测 */
    uint8_t host_closed_loop_mask;  /* bit i=1：关节 i 追 HOST 目标；0 位输出零力矩 */
    uint8_t host_target_valid_mask; /* bit i=1：关节 i 至少收到过一次 HOST 目标 */
    uint8_t rc_online;          /* RC frame is fresh; reported to the host status frame */
    float host_target_deg[ARM_MAX_JOINTS]; /* 上位机给出的多圈目标，用于状态显示/复查 */
} ArmHost_t;

typedef struct {
    uint8_t align_pending;          /* First ARM_POS_TEST cycle aligns targets to feedback. */
    uint8_t selected_joint;         /* Joint controlled by CH1. */
    uint8_t ch4_switch_armed;       /* Re-armed after CH4 returns below release threshold. */
    uint8_t ch4_gripper_armed;      /* 反向 CH4 触发夹爪：回到反向释放区后才允许下一次 */
    int16_t ch1;
    int16_t ch4;
} ArmTest_t;

/* ARM_SPD_TEST 运行状态：被测关节走速度环，其余关节在锁存的电机角上走角度环。
 * speed_mask 与 hold_mask 都为 0 的关节既无速度环也无角度环，只剩重力前馈 */
typedef struct {
    uint8_t align_pending;          /* 首次进入时锁存限位、对齐观测并锁存各电机角 */
    uint8_t selected_joint;         /* 被测关节，CH4 边沿循环切换 */
    uint8_t ch4_switch_armed;       /* CH4 回到释放区后才允许下一次切换 */
    uint8_t speed_mask;             /* bit i=1：关节 i 本周期走速度环（至多被测关节一位） */
    uint8_t hold_mask;              /* bit i=1：关节 i 在 motor_hold_deg 上走角度环 */
    int16_t ch1;
    int16_t ch4;
    float motor_hold_deg[ARM_MAX_JOINTS];   /* 角度环保持的多圈电机角 */
} ArmSpdTest_t;

/* ARM_FORCE_TEST 运行状态：关节全部开环，CH1 / CH2 / CH3 控制 TCP 系 X / Y / Z 轴力矩，CH4 触发夹爪 */
typedef struct {
    uint8_t align_pending;      /* 首次进入时锁存多圈限位 */
    uint8_t limit_blocked;      /* 1：限位保护已触发，目标力锁为 0，摇杆全部回中才解锁 */
    int16_t ch1;                /* -> TCP X 轴力矩 */
    int16_t ch2;                /* -> TCP Y 轴力矩 */
    int16_t ch3;                /* -> TCP Z 轴力矩 */
    int16_t ch4;                /* CH4 > ARM_TEST_CH4_SWITCH_THRESHOLD 边沿触发夹爪切换（抓取 <-> 松开），不再输出 Z 轴力矩 */
    uint8_t ch4_gripper_armed;  /* CH4 回到释放区后才允许下一次触发夹爪 */
    float torque_nm;            /* 单轴输出力矩幅值 N*m，<=0 时用 param.force_test_torque_nm（module_init 配置），可在线改 */
} ArmForceTest_t;

/* ARM_TRAJ 运行状态 */
typedef struct {
    uint8_t align_pending;          /* 首次进入时锁存限位并把目标对齐观测 */
    uint8_t ch4_switch_armed;       /* CH4 回到释放区后才允许下一次触发 */
    uint8_t running;                /* 轨迹正在执行 */
    uint8_t done;                   /* 上一条轨迹已执行完，目标保持在终点 */
    uint8_t reject_mask;            /* 上次触发被拒绝时，bit i = 关节 i 的终点超出限位（或参数非法时为全 1） */
    int16_t ch4;
    float t_s;                      /* 轨迹已运行时间 */
    TrajJoint_t traj;
    bool remote, remote_pending;
    float remote_abs_deg[ARM_MAX_JOINTS];
} ArmTraj_t;//测试太简陋 不要ch4原数据传了 

/* ARM_TRAJ_CART 运行状态。位姿均为 DH 末端系在基座系下的 4x4 变换，时间参数与 ARM_TRAJ 共用 */
typedef struct {
    uint8_t align_pending;          /* 首次进入时锁存限位、对齐观测，并以当前末端位姿建立 IK 目标 */
    uint8_t ch4_switch_armed;       /* CH4 回到释放区后才允许下一次触发 */
    uint8_t running;                /* 轨迹正在执行 */
    uint8_t done;                   /* 上一条轨迹已执行完，位姿保持在终点 */
    uint8_t reject;                 /* 1：上次触发时轨迹参数非法，没有启动 */
    int16_t ch4;
    float t_s;                      /* 轨迹已运行时间 */
    float end_pose[4][4];           /* 理论目标位姿：traj.end_abs_deg 按 DH 表正解，DH 末端系在基座系下，Arm_Init 时算好 */
    float end_tcp_pose[4][4];       /* 同一目标换算到 TCP 系（末端沿 z 偏移），便于和 observer.tcp_to_base 对比 */
    float pose[4][4];               /* 当前指令位姿：进入时取观测位姿，运行中随轨迹更新，下一次触发的起点 */
    TrajCart_t traj;
} ArmTrajCart_t;//不要ch4原数据传了

typedef struct {
    uint8_t align_pending;          /* 首次进入 ARM_IK 时用当前 TCP 位姿建立目标 */
    uint8_t attitude_mode;          /* 0：位置输入；1：姿态输入 */
    uint8_t ch4_switch_armed;       /* CH4 回中后允许下一次切换 */
    int16_t ch0;
    int16_t ch1;
    int16_t ch2;
    int16_t ch3;
    int16_t ch4;
    float target_position_m[ARM_VECTOR_DIM];
    float target_euler_deg[ARM_VECTOR_DIM];
} ArmIkRc_t;//答辩得改

/* AUTO2/3 共用运行状态。进入时锁存杆轴、圆心和起点，之后只推进圆周角 phi */
typedef struct {
    uint8_t align_pending;          /* 首次进入时对齐观测并锁存杆轴 / 圆心 */
    uint8_t valid;                  /* 锁存完成 */
    float phi_rad;                  /* 当前指令的圆周角（相对进入时刻） */
    float axis[3];                  /* 杆轴方向 a_d，基座系，进入时锁存 */
    float e1[3];                    /* 随圆周旋转的入口 TCP_X */
    float e2[3];                    /* 随圆周旋转的入口 TCP_Y */
    float center_m[3];              /* 入口锁存的基座系圆心 */
    float p0_rel[3];                /* 进入时 TCP 相对圆心的向量 */
    float pos_err_m;                /* 上一步位置误差 */
    float rot_err_rad;              /* 上一步杆轴方向误差 */
    float r0[3][3];                 /* 进入时 TCP 姿态（基座系）；AUTO2 的姿态目标 = Rot(axis, phi) * r0 */
} ArmAuto3_t;

/* core_x 是 AUTO1 入口 TCP_Z；x_lock 是正交化后的核心 X，二者不混用。 */
typedef struct {
    uint8_t align_pending;
    uint8_t ready;
    uint8_t frame_valid;     /* AUTO2 已建立正交基，退出后可供 AUTO3 使用 */
    float core_x[3];
    float e1[3];
    float e2[3];
    float z0[3];
    float x_lock[3];
    float z_lock[3];         /* AUTO1 最终三维拟合方向 */
    float phi2_rad;          /* 离开 AUTO2 时锁存的最终 phi（状态切换会清零 auto2.phi_rad，所以单独存一份），AUTO3 入口据此转出 x1、z1 */
    float entry_pos_m[3];
    Auto1Fit_t fit;
    float s_m;               /* AUTO1 内沿 core_z 已推进的指令位移，由 CH1 积分 */
    float pos_err_m;
} ArmAutoCore_t;

/*--------------------------------------夹爪--------------------------------------*/
typedef enum {
    ARM_GRIPPER_RELEASED = 0,   //松开：输出负力矩
    ARM_GRIPPER_GRASPING,       //抓取中：输出正力矩，等待到位区间内堵转
    ARM_GRIPPER_HELD            //抓取成功：保持抓取力矩
} ArmGripperState_t;

/* 腰电机位置速度模式发送状态（参考 gimbal 拨盘 Task_Stir）：100Hz 发帧，使能/失能清错只在边沿发一次 */
typedef struct {
    uint32_t elapsed_ms;
    uint8_t driving;
} ArmWaistCtrl_t;

typedef struct {
    ArmGripperState_t state;
    uint8_t grasp_request;      /* 上层置位，Arm_GripperUpdate 消费 */
    uint8_t release_request;
    uint8_t in_range;           /* 本周期是否在目标区间内 */
    uint32_t stall_cycles;      /* 区间内堵转连续周期数 */
    uint32_t lost_cycles;       /* 区间外堵转 / 保持中失稳连续周期数 */
    uint32_t grasp_cycles;      /* 抓取中已用周期数 */
    float angle_deg;            /* 夹爪电机多圈角 */
    float omega_dps;            /* 夹爪电机角速度 */
    float torque_cmd;           /* 本周期输出力矩 N*m，由发送层写入电机 */
} ArmGripper_t;

typedef struct {
    ArmConfig_t config;                         //初始化参数
    ArmState_t state;                           //内部状态机
    uint8_t angle_invalid_mask;       /* bit i：反馈缺失、电机状态异常或角度非有限 */
    bool protection_requested;
    bool angle_rearm_required;
    ArmObserver_t observer;                     //观测
    ArmIkType_t ik_type;                        //IK：解析/数值
    IkTopology_t ik_topology;                   //构型
    float servant_target_deg[ARM_MAX_JOINTS];   // 从机整组多圈目标，单位 deg
    ArmJointCtrl_t joint_ctrl[ARM_MAX_JOINTS];  //关节控制
    ArmGravityState_t gravity;
    ArmFrictionState_t friction;
    ArmExtForceState_t ext_force;               //TCP 六维目标力 -> 关节力矩
    ArmGripper_t gripper;                       //夹爪状态机
    ArmWaistCtrl_t waist_ctrl;                  //腰电机发送状态
    ArmOmegaDiffState_t omega_diff[ARM_MAX_JOINTS];
    ArmHost_t host;
    ArmTest_t test;
    ArmSpdTest_t spd_test;
    ArmForceTest_t force_test;
    ArmTraj_t traj;
    ArmTrajCart_t traj_cart;
    ArmIkRc_t ik_rc;
    ArmIkState_t ik;
    ArmAuto3_t auto3;
    ArmAuto3_t auto2;                           //ARM_AUTO2 运行状态（与 auto3 同结构）
    float rod_axis[3];                          //每次进入 AUTO2 刷新：进入时 TCP -Z（基座系），作为 AUTO3 转轴
    uint8_t rod_axis_valid;
    uint8_t auto_gripper_armed;                 //AUTO1/2/3 CH4 夹爪触发：回到释放区后才允许下一次
    ArmAutoCore_t auto_core;                    //贯穿 AUTO1→AUTO2→AUTO3 的科技核心交互状态
} Arm_t;

/* 实际关节数，以及全部关节的位掩码（掩码是 uint8，关节数最多 8） */
static inline uint8_t Arm_JointCount(const Arm_t *arm)
{
    return arm->config.param.joint_count;
}

static inline uint8_t Arm_AllJointsMask(const Arm_t *arm)
{
    return (uint8_t)((1U << arm->config.param.joint_count) - 1U);
}

/* 校验 joint_count（ARM_MIN_JOINTS..ARM_MAX_JOINTS）和各关节电机非空；失败返回 false，此时 arm 保持全 0、
 * joint_count = 0，所有按关节数的循环空转，Arm_Run 不会发任何指令，Arm_SetState 也拒绝离开保护态 */
bool Arm_Init(Arm_t *arm, const ArmConfig_t *config);
void Arm_Run(Arm_t *arm);
/* 状态由上层（遥控输入处理）经此修改，目标状态不属于本机角色时拒绝并返回 false */
bool Arm_SetState(Arm_t *arm, ArmState_t state);
/* Cache the receiver freshness for protocol status reporting. */
void Arm_SetRcOnline(Arm_t *arm, bool online);
/* Cache ARM_POS_TEST RC inputs before Arm_Run; target update only consumes these values. */
void Arm_SetTestInput(Arm_t *arm, int16_t ch1, int16_t ch4);
/* Cache all DT7 channels once per control period for ARM_POS_TEST and ARM_IK. */
void Arm_SetRcInput(Arm_t *arm, int16_t ch0, int16_t ch1, int16_t ch2,
                    int16_t ch3, int16_t ch4);

/* HOST 单关节目标：joint 为 0..joint_count-1。multi_turn=true 时 target_deg 为多圈角，
 * 必须落在进入 HOST 时锁存的多圈限位内；false 时按旧协议解释为单圈绝对角并映射到当前圈。
 * 只更新指定关节，其他关节保持不变。
 * closed_loop=false 时保存目标，该关节不跑 PID（只剩重力前馈；前馈关闭时输出零力矩）；只有 HOST 状态接受 */
ArmHostTargetResult_t Arm_SetHostTarget(Arm_t *arm, uint8_t joint, float target_deg,
                                        bool closed_loop, bool multi_turn);
/* HOST 链路失效或退出目标控制：关闭全部闭环、清 PID 与上一周期输出
 * 注意：状态仍是 ARM_HOST，下个 Arm_Run 起重力前馈照常叠加（遵从 ENABLE 的逻辑），
 * 所以这不再等于“零力矩”：重力前馈打开时关节会被前馈托住；要真正泄力需切 ARM_PROTECTED 或关掉重力前馈 */
void Arm_StopHostControl(Arm_t *arm);

/* 重力补偿，Arm_Run 在正运动学之后每周期调用，其他地方一般不用直接调
 * 计算原始重力矩（gravity.torque_model），再乘 param.gravity.sign 得到独立的重力指令 torque_cmd；
 * 由 Arm_JointControl 在叠加位置 PID 前做纯力矩限幅
 * 参数表为空 / 未使能 / 关节角非有限值时全部清零，不会残留上一周期的值 */
void Arm_GravityUpdate(Arm_t *arm);
/* 把 torque_cmd 清零，退出控制或关闭补偿时用 */
void Arm_GravityClear(Arm_t *arm);

/* 摩擦补偿，Arm_Run 在重力补偿之后每周期调用：tau = Fc*SignSmooth(omega) + Fv*omega，omega 为各关节电机角速度
 * 未使能 / 掩码关闭 / 结果非有限值时该轴为 0，不会残留上一周期的值 */
void Arm_FrictionUpdate(Arm_t *arm);
/* 把摩擦 torque_cmd 清零，退出控制或关闭补偿时用 */
void Arm_FrictionClear(Arm_t *arm);

/* TCP 六维目标力，Arm_Run 在摩擦补偿之后每周期调用 Arm_ExtForceUpdate：
 * 用本周期 observer.joint_deg 算雅克比，把 ext_force.wrench_tcp 映射成关节力矩 torque_joint；
 * param.use_differential 为 true 时再按差速腕换算成电机力矩 torque_cmd（否则两者相同）。不乘重力符号，TCP 系三轴正方向就是正方向。
 * 六轴已实现；七轴映射待定，目前 status = TCP_FORCE_UNSUPPORTED，torque_cmd 全 0。 */
void Arm_ExtForceUpdate(Arm_t *arm);
/* 设置 TCP 系目标力 [Fx Fy Fz Mx My Mz]（N / N*m），含非有限值时拒绝并返回 false；传 NULL 等同 Arm_ExtForceClear */
bool Arm_SetTcpWrench(Arm_t *arm, const float wrench_tcp[TCP_FORCE_DIM]);
/* 清零目标力和关节力矩并关闭使能，退出控制或关闭力控时用 */
void Arm_ExtForceClear(Arm_t *arm);
/* ARM_FORCE_TEST 每周期调用（Arm_Run 里在 Arm_ExtForceUpdate 之前）：CH1 / CH2 / CH3 -> TCP 系 Mx / My / Mz，CH4 触发夹爪，
 * 写进 ext_force.wrench_tcp；非该状态直接返回，不碰 ext_force */
void Arm_ForceTestUpdate(Arm_t *arm);
/* AUTO1/2/3 每周期调用（Arm_Run 里在 Arm_GripperUpdate 之前）：CH4 边沿触发夹爪切换；非 AUTO 状态直接返回 */
void Arm_AutoGripperUpdate(Arm_t *arm);

/* 夹爪状态机（松开 / 抓取中 / 抓取成功），Arm_Run 在摩擦补偿之后每周期调用，用 tcp_motor 的反馈：
 *   松开：输出 -release_torque；上层请求抓取 -> 抓取中
 *   抓取中：输出 +grasp_torque；角度在 [range_min, range_max] 内且 |omega| < stall_speed 持续 stall_time -> 抓取成功；
 *           在区间外堵转持续 stall_time，或超过 grasp_timeout 仍未成功 -> 回松开
 *   抓取成功：输出 +hold_torque；堵转条件持续丢失 stall_time -> 回松开
 * ARM_PROTECTED、无 tcp_motor 或反馈异常时回松开并输出零力矩。力矩方向随电机方向，实机标定后调符号 */
void Arm_GripperInit(Arm_t *arm);
void Arm_GripperUpdate(Arm_t *arm);
void Arm_GripperClear(Arm_t *arm);
void Arm_GripperGrasp(Arm_t *arm);      /* 请求抓取，仅松开状态下生效 */
void Arm_GripperRelease(Arm_t *arm);    /* 请求松开，任何状态都生效 */

#endif
