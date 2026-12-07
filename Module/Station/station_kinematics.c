#include "station_kinematics.h"

#include "position_tran.h"

void Station_UpdateObservation(Station_t *station)
{
    StationObserver_t *observer = &station->observer;

    observer->feedback_valid_mask = 0U;
    for (uint8_t i = 0U; i < STATION_JOINT_COUNT; ++i)
    {
        Motor_t *motor = &station->config.motor.joint[i]->base;
        const float direction = Motor_Direction(motor);

        Motor_UpdateFeedbackStatus(motor);
        /* LK 角度反馈直接作为关节角使用；速度已在驱动层按减速比折算。 */
        observer->joint_deg[i] =
            direction * motor->feedback.multi_angle_deg +
            station->config.param.calibration_offset_deg[i];
        observer->joint_omega_dps[i] =
            direction * motor->feedback.omega_rads * MOTOR_RAD_TO_DEG;
        if (motor->feedback_angle_valid != 0U &&
            ((observer->joint_deg[i] - observer->joint_deg[i]) == 0.0f) &&
            ((observer->joint_omega_dps[i] - observer->joint_omega_dps[i]) == 0.0f))
        {
            observer->feedback_valid_mask |= (uint8_t)(1U << i);
        }
    }
}

void Station_ForwardKinematics(Station_t *station)
{
    StationObserver_t *observer = &station->observer;
    float rotation[3][3];
    float euler_rad[STATION_VECTOR_DIM];

    DH_ForwardKinematics(station->config.param.dh, observer->joint_deg,
                         STATION_JOINT_COUNT, observer->end_to_base);
    Trans4_Mul(observer->end_to_base, station->config.param.end_to_tcp,
               observer->tcp_to_base);
    Trans4_GetPos(observer->tcp_to_base, observer->tcp_position_m);
    Trans4_GetRotation(observer->tcp_to_base, rotation);
    Matrix_ToEuler(rotation, euler_rad);
    for (uint8_t i = 0U; i < STATION_VECTOR_DIM; ++i)
    {
        observer->tcp_euler_deg[i] = euler_rad[i] * MOTOR_RAD_TO_DEG;
    }

    observer->kinematics_valid =
        station->config.param.kinematics_configured != 0U &&
        observer->feedback_valid_mask == STATION_ALL_JOINTS_MASK;
    observer->tcp_pose_valid =
        observer->kinematics_valid && station->config.param.tcp_configured != 0U;
}
