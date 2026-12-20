#include "chassis_motor_model.h"

ChassisMotorPower_t ChassisMotor_Power(const ChassisPowerModel_t *model, float rpm, float current_raw)
{
    return (ChassisMotorPower_t){
        .mechanical_w = model->torque_coeff * current_raw * rpm,
        .copper_w = model->current_loss * current_raw * current_raw,
        .speed_idle_w = model->speed_loss * rpm * rpm + model->idle_w,
    };
}
