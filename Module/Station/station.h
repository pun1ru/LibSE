#ifndef STATION_H
#define STATION_H

#include <stdbool.h>
#include <stdint.h>

#include "CAN_driver.h"
#include "bsp_gpio.h"
#include "LKMotor.h"
#include "Motor.h"
#include "arm_dynamics.h"
#include "dh.h"
#include "pid.h"

#define STATION_JOINT_COUNT      3U
#define STATION_VECTOR_DIM       3U
#define STATION_ALL_JOINTS_MASK  ((uint8_t)((1U << STATION_JOINT_COUNT) - 1U))

/* 编译期总开关；运行时还可通过 Station_SetGravityEnabled 单独切换。 */
#ifndef STATION_GRAVITY_OUTPUT
#define STATION_GRAVITY_OUTPUT   1
#endif

typedef enum {
    STATION_PROTECTED = 0,  /* 电机失能，零力矩 */
    STATION_GRAVITY,        /* 只输出重力补偿，不运行 PD */
    STATION_PD              /* 重力补偿 + PD 位置闭环 */
} StationState_t;

typedef enum {
    STATION_J0 = 0,
    STATION_J1,
    STATION_J2
} StationJoint_t;

/* 外设层 / 电机层 */
typedef struct {
    CanInstance_t *can[STATION_JOINT_COUNT];
    const GpioInstance_t *relay;
} StationPeriph_t;

typedef struct {
    LKMotor_t *joint[STATION_JOINT_COUNT];
    uint8_t motor_id[STATION_JOINT_COUNT];
} StationMotor_t;

typedef struct {
    StationState_t init_state;
} StationStateInit_t;

typedef struct {
    float min_deg;
    float max_deg;
} StationJointLimit_t;

/* 与 ArmJointGain_t 保持相同的七项参数；PD 模式下默认 ki = 0。 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float d_alpha;
    float sum_error_max;
    float output_max;
    float total_output_max;
} StationJointGain_t;

typedef struct {
    uint8_t kinematics_configured;
    uint8_t tcp_configured;
    float period_s;
    DH_Param_t dh[STATION_JOINT_COUNT];
    float end_to_tcp[4][4];
    uint16_t zero_point[STATION_JOINT_COUNT];
    float calibration_offset_deg[STATION_JOINT_COUNT];
    int8_t direction[STATION_JOINT_COUNT];
    StationJointLimit_t limit[STATION_JOINT_COUNT];
    StationJointGain_t gain[STATION_JOINT_COUNT];
    ArmGravityParam_t gravity;
} StationParam_t;

typedef struct {
    StationPeriph_t periph;
    StationMotor_t motor;
    StationStateInit_t state;
    StationParam_t param;
} StationConfig_t;

/* 观测层 */
typedef struct {
    float joint_deg[STATION_JOINT_COUNT];
    float joint_omega_dps[STATION_JOINT_COUNT];
    float end_to_base[4][4];
    float tcp_to_base[4][4];
    float tcp_position_m[STATION_VECTOR_DIM];
    float tcp_euler_deg[STATION_VECTOR_DIM];
    uint8_t feedback_valid_mask;
    uint8_t kinematics_valid;
    uint8_t tcp_pose_valid;
} StationObserver_t;

/* 控制层 */
typedef struct {
    PIDStruct pid;
    float target_deg;
    float error_deg;
    float pd_torque_nm;
    float gravity_torque_nm;
    float output_torque_nm;
} StationJointCtrl_t;

typedef struct {
    float torque_model[STATION_JOINT_COUNT];
    float torque_cmd[STATION_JOINT_COUNT];
    uint8_t model_valid;
    uint8_t output_active;
} StationGravityState_t;

typedef struct {
    StationConfig_t config;
    StationState_t state;
    StationObserver_t observer;
    StationJointCtrl_t joint_ctrl[STATION_JOINT_COUNT];
    StationGravityState_t gravity;
} Station_t;

/* 初始化三个 MG8016E-i6 LK 电机并绑定 CAN 反馈，不发送使能或力矩指令。 */
bool Station_Init(Station_t *station, const StationConfig_t *config);
bool Station_SetRelay(Station_t *station, bool enabled);

/* 放于固定周期任务中。未使能时只观测并请求反馈，不输出闭环力矩。 */
void Station_Run(Station_t *station);

/* 使能要求三个关节均已有有效反馈；使能时目标对齐当前角度。 */
bool Station_Enable(Station_t *station);
void Station_Disable(Station_t *station);
bool Station_SetState(Station_t *station, StationState_t state);

/* 独立的运行时重力补偿开关；关闭时清空上一周期的重力指令。 */
bool Station_SetGravityEnabled(Station_t *station, bool enabled);
bool Station_GravityEnabled(const Station_t *station);

bool Station_SetTargetDeg(Station_t *station, uint8_t joint, float target_deg);
bool Station_SetTargetsDeg(Station_t *station, const float target_deg[STATION_JOINT_COUNT]);

/* 将当前反馈位置保存为 RAM 内的软件零点。 */
bool Station_CalibrateZero(Station_t *station);

/* DH 与 TCP 参数待定时可保持未配置；配置后立即启用对应正解输出。 */
bool Station_SetDh(Station_t *station, const DH_Param_t dh[STATION_JOINT_COUNT]);
bool Station_SetTcpTransform(Station_t *station, const float end_to_tcp[4][4]);

#endif
