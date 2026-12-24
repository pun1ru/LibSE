#ifndef STIR_H
#define STIR_H

#include <stdint.h>

#include "Motor.h"


/* 拨盘模块，角度统一 deg，角速度 deg/s，目标与反馈都在连续（多圈）角度坐标下
 * 每个控制周期依次调用：Stir_Input -> Stir_Estimate -> Stir_Control
 * 拨盘一圈有 pocket_count 个弹位，一次拨弹转过一个弹位，沿角度减小方向（参考 hero_down）
 * MODE_POSITION：位置 rad，速度上限 rad/s。仅 command_valid 时允许任务发送。
 */

/*--------------------------------------状态机--------------------------------------*/
typedef enum {
    STIR_PROTECTED,  /* 保护：控制输出无效，发送零位置速度帧取反馈 */
    STIR_MOVING,     /* 移动：目标与反馈误差大于到位容差 */
    STIR_LOCATED,    /* 到位：误差在容差内，可以接受下一次拨弹 */
    STIR_REVERSING, /* 每次拨动最多反退一次 */
    STIR_BLOCKED     /* 恢复失败锁存，须显式保护复位 */
} StirState_t;

/*--------------------------------------输入层--------------------------------------*/
/* 只有 STIR_PROTECTED 由上层指定，其余状态由模块根据反馈判定 */
typedef struct {
    StirState_t state;
    uint8_t fire_request;       /* 非 0 表示请求拨弹，释放后才能触发下一次 */
    uint8_t fire_allowed;       /* 上层确认热量充足、摩擦轮就绪等；默认禁止 */
} StirInput_t;

/*--------------------------------------估计层--------------------------------------*/
typedef struct {
    float angle_deg;            /* 连续角度，方向按 motor->inverse 折算 */
    float omega_dps;
    float torque_nm;
    uint16_t block_count;       /* 堵转累计计数，低速高扭矩上升，其余衰减 */
    uint8_t blocked;            /* 计数到上限置 1，衰减到 0 才清除 */
    uint8_t valid;              /* 本周期取到有效反馈 */
} StirObserver_t;

/*--------------------------------------控制层--------------------------------------*/
/* 堵转判据：|omega| < speed_max_dps 且 |torque| > torque_min_nm 时计数每周期加 count_up，
 * 否则每周期减 count_down；计数限幅在 count_limit，到达上限判堵转 */
typedef struct {
    float speed_max_dps;
    float torque_min_nm;
    uint16_t count_up;
    uint16_t count_down;
    uint16_t count_limit;
} StirBlockParam_t;

typedef struct {
    Motor_t *motor;
    CanInstance_t *can;
    StirBlockParam_t block;
    uint8_t pocket_count;
    float arrive_deg;
    float preset_deg;
    float max_position_rad;
    float speed_rad_s;
    float reverse_deg;
    uint16_t reverse_ticks;
    uint8_t output_enable;
} StirConfig_t;

typedef struct {
    StirConfig_t config;
    uint8_t output_enable;
    StirState_t state;
    float target_deg;           /* 连续角度坐标下的拨盘目标 */
    StirInput_t input;
    uint8_t fire_hold;          /* 已消费请求，释放才复归 */
    uint8_t recovery_used;
    uint16_t recovery_left;
    float saved_target_deg;
    uint16_t shot_count;        /* 已下发次数，不代表成功 */
    StirObserver_t observer;
    bool bound;
    bool command_valid; /* false 时由任务失能，不能发送旧目标 */
} Stir_t;

void Stir_Init(Stir_t *stir, const StirConfig_t *config);
/* 输入只缓存，控制层使用本周期反馈判断到位。等待到位时按住可触发一次。 */
void Stir_Input(Stir_t *stir, const StirInput_t *input);
void Stir_Estimate(Stir_t *stir);
void Stir_Control(Stir_t *stir);

#endif
