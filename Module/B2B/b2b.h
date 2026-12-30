#ifndef B2B_H
#define B2B_H

#include <stdbool.h>
#include <stdint.h>

#include "CAN_driver.h"

/* 双板通信模块（B2B）：底盘板为主板，云台板/机械臂板为从板。
 * 物理层使用 CAN FD（BRS）标准帧，每帧固定 8 字节，小端序；拨盘、yaw 等电机与 B2B 帧共用该总线。
 *
 * CAN ID 分配（每个方向保留 8 个连续 ID，slot 编号即 ID 偏移）：
 *   0x300 + slot  底盘 -> 云台
 *   0x308 + slot  云台 -> 底盘
 *   0x310 + slot  底盘 -> 机械臂
 *   0x318 + slot  机械臂 -> 底盘
 *
 * 帧内容（全部 8 字节）：
 *   底盘 -> 云台
 *     slot0 裁判系统：u16 热量上限, u16 当前热量, u16 弹速 cm/s, u16 seq          10 Hz
 *     slot1 底盘 IMU：i16 roll, i16 pitch, i16 yaw（单位 0.01°）, u16 seq        500 Hz
 *     slot2 云台目标角：f32 yaw_deg, f32 pitch_deg                                 20 Hz
 *     slot3 状态机：u8 state, u8 substate, u8 flags, u8 extra, u32 stamp_ms       20 Hz
 *     slot4 时间戳：u32 stamp_ms, u16 seq, u16 保留                                20 Hz
 *   云台 -> 底盘
 *     slot0 状态机反馈：u8 state, u8 substate, u8 flags, u8 extra, u32 stamp_ms    20 Hz
 *     slot1 云台实际角：f32 yaw_deg, f32 pitch_deg                                 20 Hz
 *     slot2 时间戳：u32 stamp_ms, u16 seq, u16 保留                                20 Hz
 *   底盘 -> 机械臂
 *     slot0 状态机：u8 state, u8 substate, u8 flags, u8 extra, u32 stamp_ms       20 Hz
 *           （flags 同时携带取矿标志和矿位索引，见下方位定义）
 *     slot1 关节目标 0~3：4 × i16（单位 0.01°）                                    20 Hz
 *     slot2 关节目标 4~6：3 × i16（单位 0.01°）+ 2 字节保留                        20 Hz
 *     slot3 底盘 IMU：同底盘 -> 云台 slot1                                         500 Hz
 *     slot4 时间戳：u32 stamp_ms, u16 seq, u16 保留                                20 Hz
 *   机械臂 -> 底盘
 *     slot0 状态反馈：u8 state, u8 substate, u8 flags, u8 extra, u32 stamp_ms      20 Hz
 *     slot1 实际角 0~3：4 × i16（单位 0.01°）                                      20 Hz
 *     slot2 实际角 4~6：3 × i16（单位 0.01°）+ 2 字节保留                          20 Hz
 *     slot3 时间戳：u32 stamp_ms, u16 seq, u16 保留                                20 Hz
 *
 * 状态字段为平铺两-level，不传输分层状态机的层级：
 *   state    顶层：保护 / 使能（B2BTopState_t）
 *   substate 子状态：云台为普通/自瞄（B2BGimbalSubstate_t），机械臂为 QP 状态
 *            （B2BArmSubstate_t），实际含义按发送方角色决定
 *   flags    位标志，每位一个含义：云台为摩擦轮/拨盘状态，底盘->机械臂为取矿标志+矿位，
 *            机械臂->底盘为夹爪状态
 *   extra    保留，填 0
 * 频率由 B2BParam_t 配置（毫秒周期，0 表示不发送），普通帧由 B2B_Transmit 分频，IMU 由 INS 按采样周期触发。
 * 接收在 CAN 中断里只缓存原始帧，解析和超时判断在任务上下文 B2B_Update 中完成。 */

#define B2B_FRAME_SIZE          8U
#define B2B_ID_C2G_BASE         0x300U
#define B2B_ID_G2C_BASE         0x308U
#define B2B_ID_C2A_BASE         0x310U
#define B2B_ID_A2C_BASE         0x318U
#define B2B_ARM_JOINT_COUNT     7U
#define B2B_SLOT_MAX            8U
#define B2B_ANGLE_SCALE         100.0f      /* 角度定点单位：0.01 deg */

typedef enum {
    B2B_ROLE_CHASSIS = 0,   /* 主板 */
    B2B_ROLE_GIMBAL,
    B2B_ROLE_ARM,
    B2B_ROLE_COUNT
} B2BRole_t;

typedef struct {
    uint16_t heat_limit;
    uint16_t heat;
    uint16_t bullet_speed_cm_s;
    uint16_t seq;
} B2BReferee_t;

/* 角度为 0.01 deg 定点，避免一帧装不下 3 个 float */
typedef struct {
    int16_t roll_cdeg;
    int16_t pitch_cdeg;
    int16_t yaw_cdeg;
    uint16_t seq;
} B2BImu_t;

typedef struct {
    float yaw_deg;
    float pitch_deg;
} B2BAngle_t;

/* 顶层 state：所有板共用 */
typedef enum {
    B2B_STATE_PROTECT = 0U,
    B2B_STATE_ENABLE = 1U,
} B2BTopState_t;

/* 云台 substate 与 flags */
typedef enum {
    B2B_GIMBAL_SUB_NORMAL = 0U,
    B2B_GIMBAL_SUB_AUTO_AIM = 1U,
} B2BGimbalSubstate_t;

#define B2B_GIMBAL_FLAG_FRIC        (1U << 0)   /* bit0 摩擦轮使能 */
#define B2B_GIMBAL_FLAG_STIR        (1U << 1)   /* bit1 拨盘使能 */

/* 机械臂 substate 与 flags */
typedef enum {
    B2B_ARM_SUB_SERVANT = 0U,
    B2B_ARM_SUB_PLANNING,
    B2B_ARM_SUB_FEEDBACK,
    B2B_ARM_SUB_AUTO1,
    B2B_ARM_SUB_AUTO2,
    B2B_ARM_SUB_AUTO3,
    B2B_ARM_SUB_FREE,
    B2B_ARM_SUB_IK = 7U,
    B2B_ARM_SUB_STAIR = 8U,
} B2BArmSubstate_t;

/* 底盘 -> 机械臂 flags：bit0 取矿中，bit1~3 矿位索引（0~7） */
// Chassis -> arm: one-hot pose flags, only valid in STAIR.
#define B2B_ARM_FLAG_FOLLOW         (1U << 4)
#define B2B_ARM_FLAG_STAIR1         (1U << 5)
#define B2B_ARM_FLAG_STAIR2         (1U << 6)
#define B2B_ARM_FLAG_STAIR3         (1U << 7)
#define B2B_ARM_POSE_MASK           0xF0U
#define B2B_ARM_MINE_ACTIVE         (1U << 0)
#define B2B_ARM_MINE_INDEX_SHIFT    1U
#define B2B_ARM_MINE_INDEX_MASK     (0x07U << B2B_ARM_MINE_INDEX_SHIFT)

/* 机械臂 -> 底盘 flags：bit0 夹爪状态，1=夹紧/闭合 */
#define B2B_ARM_FLAG_GRIPPER        (1U << 0)

typedef struct {
    uint8_t state;      /* B2BTopState_t */
    uint8_t substate;   /* 按方向：云台 B2BGimbalSubstate_t / 机械臂 B2BArmSubstate_t */
    uint8_t flags;      /* 按方向：B2B_GIMBAL_FLAG_* / B2B_ARM_FLAG_* */
    uint8_t extra;      /* 保留 */
} B2BState_t;

typedef struct {
    int16_t joint_cdeg[B2B_ARM_JOINT_COUNT];
} B2BArmAngles_t;

/* 发送数据与接收数据共用同一结构：每个角色只填自己负责发送的字段 */
typedef struct {
    B2BReferee_t referee;
    B2BImu_t imu;
    B2BAngle_t gimbal_target;
    B2BAngle_t gimbal_actual;
    B2BState_t state;           /* 子板发送反馈；各角色接收状态均解到此字段 */
    B2BState_t gimbal_state;    /* 主板 -> 云台 0x303 */
    B2BState_t arm_state;       /* 主板 -> 机械臂 0x310 */
    B2BArmAngles_t arm_targets;
    B2BArmAngles_t arm_actual;
    uint32_t timestamp_ms;
} B2BData_t;

/* 各报文发送周期（ms），0 表示关闭 */
typedef struct {
    uint16_t referee_ms;
    uint16_t imu_ms;
    uint16_t gimbal_target_ms;
    uint16_t gimbal_actual_ms;
    uint16_t state_ms;
    uint16_t arm_targets_ms;
    uint16_t arm_actual_ms;
    uint16_t timestamp_ms;
    uint32_t peer_timeout_ms;
} B2BParam_t;

typedef struct {
    CanInstance_t *can;
    B2BRole_t role;
    B2BParam_t param;
} B2BConfig_t;

typedef struct {
    uint8_t data[B2B_FRAME_SIZE];
    uint8_t length;
    uint32_t seq;           /* 中断每写一次递增，任务据此发现新帧 */
    uint32_t tick_ms;
} B2BRxRaw_t;

typedef struct {
    B2BConfig_t config;
    B2BData_t tx;
    B2BData_t rx[B2B_ROLE_COUNT];       /* 按发送方角色保存最近解析结果 */
    bool online[B2B_ROLE_COUNT];
    volatile B2BRole_t active_peer;  /* 主板发布给 INS；0 表示无唯一子板 */
    uint8_t peer_slots;             /* 本次选中子板后收到的反馈槽位 */
    uint8_t tx_started[4][B2B_SLOT_MAX];
    uint32_t last_send_ms[4][B2B_SLOT_MAX];
    uint32_t tx_count[4][B2B_SLOT_MAX];
    uint32_t tx_drop[4][B2B_SLOT_MAX];
    uint32_t rx_slot_count[B2B_ROLE_COUNT][B2B_SLOT_MAX];
    uint32_t rx_slot_last_ms[B2B_ROLE_COUNT][B2B_SLOT_MAX];
    B2BRxRaw_t rx_raw[B2B_ROLE_COUNT][B2B_SLOT_MAX];
    uint32_t rx_parsed[B2B_ROLE_COUNT][B2B_SLOT_MAX];
    uint32_t rx_last_ms[B2B_ROLE_COUNT];
    uint32_t rx_frame_count[B2B_ROLE_COUNT];
    uint32_t timestamp_seq;
    bool bound;
} B2B_t;

/* 默认周期：除 IMU 为 500Hz 外其余报文均为 20Hz，对端超时 100ms */
B2BParam_t B2B_ParamDefault(void);

/* 角度定点换算：0.01 deg，超出 int16 范围时饱和 */
int16_t B2B_DegToCdeg(float deg);
float B2B_CdegToDeg(int16_t cdeg);

/* 绑定 CAN 接收并复位状态，必须在 CAN 启动前调用 */
bool B2B_Init(B2B_t *b2b, const B2BConfig_t *config);
/* RobotTask 独占普通收发，先 Update 再决策、Input、Transmit。 */
void B2B_Update(B2B_t *b2b, uint32_t now_ms);
void B2B_Input(B2B_t *b2b, const B2BData_t *data);
void B2B_Transmit(B2B_t *b2b, uint32_t now_ms);
/* 仅 INS 任务调用，每次一份新样本；imu_ms 为 0 时禁发。 */
void B2B_SendImu(B2B_t *b2b, const B2BImu_t *imu);

/* 读取某个发送方的接收数据与在线状态；需在 B2B_Update 之后读取 */
const B2BData_t *B2B_Rx(const B2B_t *b2b, B2BRole_t sender);
bool B2B_Online(const B2B_t *b2b, B2BRole_t sender);

#endif
