#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "CAN_driver.h"
#include "Motor.h"

typedef struct {
    float p_min;
    float p_max;
    float v_min;
    float v_max;
    float kp_min;
    float kp_max;
    float kd_min;
    float kd_max;
    float t_min;
    float t_max;
} LSB;

typedef enum{
    DM_4310,
    DM_4340,
    DM_6006,
    DM_8009,
    DM_6248     /* 达妙 J6248P */
}MotorType_t;
typedef struct {
    MotorType_t motor_type;
    uint16_t motor_id;
    uint16_t feedback_id;
    uint16_t zero_point;
    bool inverse;
    ControlMode_t control_mode;
    LSB lsb;
    bool direct_multi_turn; /* 驱动器连续多圈：MIT 使用软件零点，位置模式使用原生零点 */
} DMMotorConfig_t;

typedef struct {
    Motor_t base;
    DMMotorConfig_t motor_config;
} DMMotor_t;

void DMMotor_Init(DMMotor_t *motor, BSP_CAN_Handle_t *can,
                  const DMMotorConfig_t *config);
void DMMotor_SendCommand(DMMotor_t *motor);
void DMMotor_Feedback(DMMotor_t *motor, const uint8_t data[8], uint32_t rec_id);

/* 减速比取自 DM-J4310-2EC、DM-J6006-2EC 手册 */
#define DM4310_GEAR_RATIO 10.0f
#define DM6006_GEAR_RATIO 6.0f
/* 老工程 engineer26orangemaster 的 MOTORDM4340_Reductionratio = 40 */
#define DM4340_GEAR_RATIO 40.0f
/* J8009P/J6248P 减速比暂定，实机按电机上位机确认后修改 */
#define DM8009_GEAR_RATIO 9.0f
#define DM6248_GEAR_RATIO 48.0f

#define DM4310_P_MIN -3.14159f
#define DM4310_P_MAX 3.14159f
#define DM4310_V_MIN -45.0f
#define DM4310_V_MAX 45.0f
#define DM4310_KP_MIN 0.0f
#define DM4310_KP_MAX 500.0f
#define DM4310_KD_MIN 0.0f
#define DM4310_KD_MAX 5.0f
#define DM4310_T_MIN -18.0f
#define DM4310_T_MAX 18.0f

/* engineer26orangediy 工程使用的 DM4310 LSB，与电机上位机里的 PMAX/VMAX/TMAX 必须一致 */
#define DM4310_LEGACY_P_MIN -12.5f
#define DM4310_LEGACY_P_MAX 12.5f
#define DM4310_LEGACY_V_MIN -30.0f
#define DM4310_LEGACY_V_MAX 30.0f
#define DM4310_LEGACY_KP_MIN 0.0f
#define DM4310_LEGACY_KP_MAX 500.0f
#define DM4310_LEGACY_KD_MIN 0.0f
#define DM4310_LEGACY_KD_MAX 5.0f
#define DM4310_LEGACY_T_MIN -10.0f
#define DM4310_LEGACY_T_MAX 10.0f
/* 暂时使用旧工程的 LSB：1 用 DM4310_LEGACY_*，0 用上面的 DM4310_* */
#define DM4310_USE_LEGACY_LSB 0
/* 老工程 PitchF 的电机上位机 PMAX 是 3.14，其余 LSB 与 DM4310_LEGACY_* 相同 */
#define DM4310_LEGACY_PITCHF_P_MIN -3.14f
#define DM4310_LEGACY_PITCHF_P_MAX 3.14f

/* MIT limits must match the values configured in the motor controller. */
#define DM6006_P_MIN -3.14f
#define DM6006_P_MAX 3.14f
#define DM6006_V_MIN -45.0f
#define DM6006_V_MAX 45.0f
#define DM6006_KP_MIN 0.0f
#define DM6006_KP_MAX 500.0f
#define DM6006_KD_MIN 0.0f
#define DM6006_KD_MAX 5.0f
#define DM6006_T_MIN -12.0f
#define DM6006_T_MAX 12.0f

/* J8009P / J6248P 的 LSB，按电机调试工具当前实测配置同步（每组电机各自参数在 App/Init/motor_init.c 显式给出） */
#define DM8009_P_MIN -3.14159f
#define DM8009_P_MAX 3.14159f
#define DM8009_V_MIN -45.0f
#define DM8009_V_MAX 45.0f
#define DM8009_KP_MIN 0.0f
#define DM8009_KP_MAX 500.0f
#define DM8009_KD_MIN 0.0f
#define DM8009_KD_MAX 5.0f
#define DM8009_T_MIN -54.0f
#define DM8009_T_MAX 54.0f

/* DM-J6248P-2EC：调试工具配置为位置速度模式，PMAX 12.5536 / VMAX 20 / TMAX 120 */
#define DM6248_P_MIN -12.5536f
#define DM6248_P_MAX 12.5536f
#define DM6248_V_MIN -20.0f
#define DM6248_V_MAX 20.0f
#define DM6248_KP_MIN 0.0f
#define DM6248_KP_MAX 500.0f
#define DM6248_KD_MIN 0.0f
#define DM6248_KD_MAX 5.0f
#define DM6248_T_MIN -120.0f
#define DM6248_T_MAX 120.0f

#endif
