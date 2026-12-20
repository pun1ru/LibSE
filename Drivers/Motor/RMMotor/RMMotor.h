#ifndef RMMOTOR_H
#define RMMOTOR_H

#include <stdint.h>

#include "CAN_driver.h"
#include "Motor.h"

#define RM_C610_CURRENT_LIMIT 10000.0f
#define RM_C620_CURRENT_LIMIT 16384.0f
#define RM_GM6020_CURRENT_LIMIT 16384.0f
#define RM_GM6020_VOLTAGE_LIMIT 25000.0f
#define RM_C610_CURRENT_PER_LSB (10.0f / 10000.0f)
#define RM_C620_CURRENT_PER_LSB (20.0f / 16384.0f)
#define RM_GM6020_CURRENT_PER_LSB (3.0f / 16384.0f)
#define RM_C620_FEEDBACK_ID_BASE 0x200U
/* 减速比：C620 配 M3508 取自手册，C610 配 M2006 的 36 手册里没有，凭经验填写待核对，GM6020 无减速箱 */
#define RM_C610_GEAR_RATIO 36.0f
#define RM_C620_GEAR_RATIO (3591.0f / 187.0f)
#define RM_GM6020_GEAR_RATIO 1.0f
/* 转矩常数取自 GM6020 手册 741 mN*m/A，无减速箱，输出轴口径；C610/C620 手册未给，不提供 */
#define RM_GM6020_TORQUE_CONSTANT 0.741f

typedef enum {
    RM_C610,
    RM_C620,
    RM_GM6020
} RMMotorType_t;

typedef enum {
    RM_CURRENT,
    RM_VOLTAGE
} RMMotorMode_t;

typedef struct {
    RMMotorType_t motor_type;
    RMMotorMode_t mode;
    uint8_t motor_id;
    uint16_t zero_point;
    bool inverse;
    ControlMode_t control_mode;
} RMMotorConfig_t;

typedef struct RMMotor RMMotor_t;

typedef struct {
    BSP_CAN_Handle_t *can;
    uint16_t tx_id;
    RMMotor_t *motors[4];
} RMMotorGroup_t;

struct RMMotor {
    Motor_t base;
    RMMotorConfig_t motor_config;
    RMMotorGroup_t *group;
};

/* C610/C620: 0x200 (ID 1-4), 0x1FF (ID 5-8).
 * GM6020 voltage: 0x1FF/0x2FF; current: 0x1FE/0x2FE.
 * A CAN bus must have only one group for each TX ID. Feedback IDs can
 * also overlap between C610/C620 and GM6020.
 */
/* 检查 C620 的组帧槽位、发送 ID 和反馈 ID 是否匹配。 */
bool RMMotor_IsC620Registered(const RMMotor_t *motor);
void RMMotorGroup_Init(RMMotorGroup_t *group, BSP_CAN_Handle_t *can,
                       uint16_t tx_id);
void RMMotor_Init(RMMotor_t *motor, RMMotorGroup_t *group,
                  const RMMotorConfig_t *config);

/* motorcmd.current is the signed protocol setpoint: C610 +/-10000,
 * C620 +/-16384, GM6020 current +/-16384 or voltage +/-25000.
 * Both send callbacks transmit all four slots of the motor's group.
 * GM6020 in RM_CURRENT mode also accepts MODE_TORQUE: motorcmd.torque (N*m) is
 * converted with RM_GM6020_TORQUE_CONSTANT, so +/-16384 is about +/-2.22 N*m.
 */
void RMMotor_SendGroupCommand(RMMotor_t *motor);
void RMMotor_Feedback(RMMotor_t *motor, const uint8_t data[8], uint32_t rec_id);

#endif
