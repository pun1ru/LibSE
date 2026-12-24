#ifndef KRAB_H
#define KRAB_H
#include "FreeRTOS.h"
#include "queue.h"
#include "RMMotor.h"
#include "super_cap.h"
#include "DMMotor.h"
#include "pid.h"
#include "mecanum.h"
#include "chassis_power.h"

typedef enum { KRAB_PROTECTED = 0, KRAB_NORMAL } KrabState_t;
typedef enum {
    KRAB_FL = CHASSIS_FL, KRAB_FR = CHASSIS_FR, KRAB_BR = CHASSIS_BR, KRAB_BL = CHASSIS_BL,
    KRAB_WHEEL_COUNT = CHASSIS_WHEEL_COUNT
} KrabWheel_t;

/* 外部先初始化同一组的四个 C620，指针按轮位而非 CAN ID 排列。 */
typedef struct {
    CanInstance_t *can;           // 四个行走电机共用的 CAN
    CanInstance_t *joint_can;     // 四个抬腿关节
    CanInstance_t *super_cap_can; // 超级电容 CAN，可与电机共用；NULL 不绑定
    uint16_t super_cap_rx_id;    // 控制板反馈标准帧 ID，由应用层指定
    uint16_t super_cap_tx_id;    // 主控向电容板发送功率限制的标准帧 ID
} KrabPeriph_t;
/* 同一轮位下标对应一个行走电机和一个关节电机，与各自拨码 ID 无关。 */
typedef struct {
    RMMotor_t *wheel[KRAB_WHEEL_COUNT];
    DMMotor_t *joint[KRAB_WHEEL_COUNT];
} KrabMotor_t;
typedef struct {
    bool wheel_output_enabled;   // 默认禁止行走电流，不影响反馈与控制解算
    ChassisGeometry_t geometry;
    float wheel_radius_m;
    float power_limit_w; // 基础功率预算，电容反馈超时回退到此值
    ChassisEnergyConfig_t energy;
    ChassisAllocationConfig_t allocation;
    ChassisPowerModel_t power_model;
    float feedforward_raw_per_mps;
    float current_limit_raw;
    struct { float kp, kd, d_alpha; } speed[KRAB_WHEEL_COUNT];
} KrabParam_t;

typedef struct {
    QueueHandle_t cmd_queue;    /* NULL、队列为空或指令超时都按保护处理 */
    uint32_t cmd_timeout_ms;
} KrabComm_t;

typedef struct {
    KrabPeriph_t periph;
    KrabMotor_t motor;
    KrabParam_t param;
    KrabComm_t comm;
} KrabConfig_t;

/* 默认车体系。云台系输入时，yaw 为云台相对底盘的逆时针角。 */
typedef struct {
    KrabState_t state;
    float vx_mps, vy_mps, wz_radps;
    bool gimbal_frame;
    float yaw_rad;
} KrabInput_t;

/* 输入层队列元素：Robot 层投递，Krab 任务按 publish_tick 判超时 */
typedef struct {
    KrabInput_t cmd;
    TickType_t publish_tick;
} KrabCmdMail_t;

typedef struct {
    bool online;
    float motor_rpm[KRAB_WHEEL_COUNT];
    float wheel_angle_rad[KRAB_WHEEL_COUNT]; // 轮端多圈角，按安装方向修正
    ChassisWheels_t wheels;
    bool joint_online[KRAB_WHEEL_COUNT];
    float joint_angle_rad[KRAB_WHEEL_COUNT];
    ChassisTwist_t chassis;
} KrabObserver_t;

typedef struct {
    PIDStruct speed_pid[KRAB_WHEEL_COUNT];
    ChassisWheels_t target;
    float target_rpm[KRAB_WHEEL_COUNT];
    float request_raw[KRAB_WHEEL_COUNT];
    float output_raw[KRAB_WHEEL_COUNT];
} KrabWheelControl_t;

typedef struct {
    KrabConfig_t config;
    Mecanum_t drive;
    bool initialized;
    KrabState_t state;
    enum { JOINT_BOOT, JOINT_OFF, JOINT_CLEARED, JOINT_STARTING, JOINT_RUNNING, JOINT_LOCKED } joint_phase;
    uint32_t joint_enable_ms;
    KrabInput_t input;
    ChassisTwist_t chassis_input;
    KrabObserver_t observer;
    SuperCap_t super_cap;
    KrabWheelControl_t wheel;
    ChassisPowerResult_t power;
} Krab_t;

/* 初始化时绑定反馈。Krab_Run 内含输入层（从 comm.cmd_queue 取指令）再观测、控制、一次组发送 */
bool Krab_Init(Krab_t *krab, const KrabConfig_t *config);
void Krab_Input(Krab_t *krab, const KrabInput_t *input);
/* 输入层：从 comm.cmd_queue 取最新指令，队列为 NULL/为空/超时按保护处理 */
void Krab_InputUpdate(Krab_t *krab);
void Krab_Estimate(Krab_t *krab);
void Krab_Control(Krab_t *krab);
void Krab_Run(Krab_t *krab);
#endif
