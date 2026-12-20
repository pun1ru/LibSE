#ifndef LIBSE_CHASSIS_MOTOR_MODEL_H
#define LIBSE_CHASSIS_MOTOR_MODEL_H

typedef struct {
    float torque_coeff, speed_loss, current_loss, idle_w;
} ChassisPowerModel_t;
//祖传参数
#define CHASSIS_POWER_M3508_INIT {1.99688994e-6f, 4e-7f, 2.5e-7f, 0.5f}

typedef struct {
    float mechanical_w; // 正向驱动为正，制动为负
    float copper_w;
    float speed_idle_w;
} ChassisMotorPower_t;

/* 输入为电机转子 RPM 和协议电流值，系数需与驱动单位一致。 */
ChassisMotorPower_t ChassisMotor_Power(const ChassisPowerModel_t *model, float rpm, float current_raw);
#endif
