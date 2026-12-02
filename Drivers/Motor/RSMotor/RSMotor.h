#ifndef RSMOTOR_H
#define RSMOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "CAN_driver.h"
#include "Motor.h"

#define RS_CAN_ID_MASTER_MAX            0x7FU
#define RS_CAN_ID_MOTOR_MAX             0x7FU
#define RS_ENCODER_RANGE                65535U
#define RS_GEAR_RATIO                   9.0f

#define RS03_POSITION_MIN               (-12.57f)
#define RS03_POSITION_MAX               12.57f
#define RS03_VELOCITY_MIN               (-20.0f)
#define RS03_VELOCITY_MAX               20.0f
#define RS03_TORQUE_MIN                 (-60.0f)
#define RS03_TORQUE_MAX                 60.0f
#define RS03_CURRENT_LIMIT              43.0f

#define RS04_POSITION_MIN               (-12.57f)
#define RS04_POSITION_MAX               12.57f
#define RS04_VELOCITY_MIN               (-15.0f)
#define RS04_VELOCITY_MAX               15.0f
#define RS04_TORQUE_MIN                 (-120.0f)
#define RS04_TORQUE_MAX                 120.0f
#define RS04_CURRENT_LIMIT              90.0f

#define RS_KP_MIN                       0.0f
#define RS_KP_MAX                       5000.0f
#define RS_KD_MIN                       0.0f
#define RS_KD_MAX                       100.0f

typedef enum {
    RS03,
    RS04
} RSMotorModel_t;

typedef struct {
    RSMotorModel_t model;
    uint8_t motor_id;
    uint8_t master_id;
    uint16_t zero_point;
    bool inverse;
    ControlMode_t control_mode;
} RSMotorConfig_t;

typedef struct {
    Motor_t base;
    RSMotorConfig_t motor_config;
    int8_t active_control_mode;
    uint32_t feedback_id;
} RSMotor_t;

void RSMotor_Init(RSMotor_t *motor, FDCAN_HandleTypeDef *can,
                  const RSMotorConfig_t *config);
void RSMotor_SendCommand(RSMotor_t *motor);
void RSMotor_RequestFeedback(RSMotor_t *motor);
void RSMotor_Feedback(RSMotor_t *motor, const uint8_t data[8],
                      uint32_t rec_id);

#endif
