#ifndef LIBSE_CHASSIS_KINEMATICS_H
#define LIBSE_CHASSIS_KINEMATICS_H
#include <stdbool.h>

/* 车体系 X 前 Y 左，逆时针为正。轮位按左前、右前、右后、左后排列。 */
typedef enum { CHASSIS_FL, CHASSIS_FR, CHASSIS_BR, CHASSIS_BL, CHASSIS_WHEEL_COUNT } ChassisWheel_t;
typedef enum { CHASSIS_MECANUM, CHASSIS_SWERVE, CHASSIS_OMNI } ChassisType_t;
typedef struct { float half_length_m, half_width_m; } ChassisGeometry_t;
typedef struct { float vx_mps, vy_mps, wz_radps; } ChassisTwist_t;
typedef struct {
    float speed_mps[CHASSIS_WHEEL_COUNT];
    float angle_rad[CHASSIS_WHEEL_COUNT]; // 仅舵轮使用，相对车头的滚动方向
} ChassisWheels_t;

typedef struct Chassis Chassis_t;
typedef struct {
    void (*inverse)(const Chassis_t *, const ChassisTwist_t *, ChassisWheels_t *);
    void (*forward)(const Chassis_t *, const ChassisWheels_t *, ChassisTwist_t *);
} ChassisOps_t;
struct Chassis {
    ChassisType_t type;
    ChassisGeometry_t geometry;
    const ChassisOps_t *ops;
};

/* 与 Motor_t 相同：具体类型内嵌 base，初始化成功后通过 base 调用。 */
bool Chassis_BaseInit(Chassis_t *base, ChassisType_t type, ChassisGeometry_t geometry, const ChassisOps_t *ops);
void Chassis_Inverse(const Chassis_t *base, const ChassisTwist_t *body, ChassisWheels_t *wheels);
void Chassis_Forward(const Chassis_t *base, const ChassisWheels_t *wheels, ChassisTwist_t *body);
#endif
