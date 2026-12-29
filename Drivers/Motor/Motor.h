#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "CAN_driver.h"

typedef enum {
    MODE_POSITION,  /* Position control mode */
    MODE_VELOCITY,  /* Velocity control mode */
    MODE_TORQUE,    /* Torque control mode */
    MODE_CURRENT,   /* Current control mode */
    MODE_MIT,       /* MIT control mode */
} ControlMode_t;

typedef enum {
    MOTOR_DISABLED,
    MOTOR_ENABLED,
    MOTOR_FAULT,
    MOTOR_OVERVOLTAGE,
    MOTOR_UNDERVOLTAGE,
    MOTOR_OVERCURRENT,
    MOTOR_MOS_OVERTEMP,
    MOTOR_COIL_OVERTEMP,
    MOTOR_COMM_LOST,
    MOTOR_OVERLOAD,
    MOTOR_NO_FEEDBACK
} MotorStatus_t;

typedef struct {
    ControlMode_t control_mode;
    float position;
    float velocity;
    float torque;
    float current;
    float kp;
    float kd;
} MotorCmd_t;

#define MOTOR_PI              3.141592653589793f
#define MOTOR_TWO_PI          (2.0f * MOTOR_PI)
#define MOTOR_RAD_TO_DEG      (180.0f / MOTOR_PI)
#define MOTOR_DEG_TO_RAD      (MOTOR_PI / 180.0f)
#define MOTOR_RADS_TO_RPM     (60.0f / MOTOR_TWO_PI)
#define MOTOR_RPM_TO_RADS     (MOTOR_TWO_PI / 60.0f)
#define MOTOR_FEEDBACK_TIMEOUT_MS  100U

typedef struct {
    uint32_t timestamp;                  /* Feedback function call count */
    uint8_t error_id;                    /* Motor error code */
    MotorStatus_t status;                /* Motor status */
    uint16_t encoder;                    /* Raw encoder value */
    float abs_angle_rad;                 /* Zeroed single-turn angle, rad */
    float abs_angle_deg;                 /* Zeroed single-turn angle, deg */
    float multi_angle_rad;               /* Multi-turn angle, rad */
    float multi_angle_deg;               /* Multi-turn angle, deg */
    float velocity_rpm;                  /* Speed, rpm */
    float omega_rads;                    /* Angular velocity, rad/s */
    float torque_nm;                     /* Torque, N*m */
    float temp;                          /* Temperature, deg C */
    float current;                       /* Motor current, A */
} Feedback_t;

typedef struct Motor_t Motor_t;
typedef struct {
    void (*enable)(Motor_t *motor);
    void (*disable)(Motor_t *motor);
    void (*protect)(Motor_t *motor);
    void (*sendcommand)(Motor_t *motor);
    void (*sendgroupcommand)(Motor_t *motor);
    void (*requestfeedback)(Motor_t *motor);
    void (*clearerror)(Motor_t *motor);
    void (*getfeedback)(Motor_t *motor, const uint8_t *data, uint32_t rec_id);
    /* 零点相对电机角(rad) -> 原生 MIT 协议位置(rad)。 */
    bool (*mit_position)(const Motor_t *motor, float target, float *position);
} MotorOps_t;

struct Motor_t {
    Feedback_t feedback;
    MotorCmd_t motorcmd;
    MotorOps_t motorops;
    BSP_CAN_Handle_t *can;
    uint32_t feedback_id;
    uint32_t feedback_id_mask;
    uint16_t zero_point;
    bool inverse;
    float gear_ratio;
    float torque_constant;
    int32_t multi_turn_count;
    float last_abs_angle_rad;
    uint32_t last_feedback_ms;
    uint32_t last_feedback_timestamp;
    uint8_t feedback_angle_valid;
};

/* Direction multiplier used by callers to align feedback with commands. */
static inline float Motor_Direction(const Motor_t *motor)
{
    return motor->inverse ? -1.0f : 1.0f;
}

/* Initialize the common base before assigning driver-specific callbacks. */
void Motor_BaseInit(Motor_t *motor, BSP_CAN_Handle_t *can,
                    uint16_t zero_point, bool inverse, float gear_ratio);

/* Bind a standard or extended feedback frame. Extended IDs use the mask. */
bool Motor_BindCan(Motor_t *motor, CanInstance_t *can);

/* Update wrapped and software multi-turn angles. */
void Motor_UpdateFeedbackAngle(Motor_t *motor, float angle_rad);

/* Poll feedback liveness and mark stale feedback. */
void Motor_UpdateFeedbackStatus(Motor_t *motor);

#endif
