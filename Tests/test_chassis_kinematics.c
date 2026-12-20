#include "mecanum.h"
#include "omni.h"
#include "swerve.h"
#include <assert.h>
#include <math.h>

int main(void)
{
    const ChassisGeometry_t geometry = {0.25f, 0.18f};
    Mecanum_t mecanum;
    Omni_t omni;
    Swerve_t swerve;
    assert(!Mecanum_Init(&mecanum, (ChassisGeometry_t){0}));
    assert(Mecanum_Init(&mecanum, geometry));
    assert(Omni_Init(&omni, geometry));
    assert(Swerve_Init(&swerve, geometry));
    const Chassis_t *drives[] = {&mecanum.base, &omni.base, &swerve.base};
    ChassisWheels_t wheels;
    const ChassisTwist_t forward = {1, 0, 0};
    Chassis_Inverse(&mecanum.base, &forward, &wheels);
    assert(wheels.speed_mps[CHASSIS_FL] == 1 && wheels.speed_mps[CHASSIS_FR] == 1);
    assert(wheels.speed_mps[CHASSIS_BR] == 1 && wheels.speed_mps[CHASSIS_BL] == 1);
    Chassis_Inverse(&mecanum.base, &(ChassisTwist_t){0, 1, 0}, &wheels);
    assert(wheels.speed_mps[CHASSIS_FL] == -1 && wheels.speed_mps[CHASSIS_FR] == 1);
    assert(wheels.speed_mps[CHASSIS_BR] == -1 && wheels.speed_mps[CHASSIS_BL] == 1);
    Chassis_Inverse(&mecanum.base, &(ChassisTwist_t){0, 0, 1}, &wheels);
    assert(wheels.speed_mps[CHASSIS_FL] < 0 && wheels.speed_mps[CHASSIS_FR] > 0);
    assert(wheels.speed_mps[CHASSIS_BR] > 0 && wheels.speed_mps[CHASSIS_BL] < 0);
    Chassis_Inverse(&omni.base, &forward, &wheels);
    assert(fabsf(wheels.speed_mps[CHASSIS_FL] + sqrtf(0.5f)) < 1e-6f);
    assert(fabsf(wheels.speed_mps[CHASSIS_FR] - sqrtf(0.5f)) < 1e-6f);
    Chassis_Inverse(&swerve.base, &forward, &wheels);
    assert(wheels.speed_mps[CHASSIS_FL] == 1 && wheels.angle_rad[CHASSIS_FL] == 0);
    for (unsigned i = 0; i < sizeof(drives) / sizeof(drives[0]); ++i)
    for (int x = -3; x <= 3; ++x)
    for (int y = -3; y <= 3; ++y)
    for (int w = -3; w <= 3; ++w) {
        ChassisTwist_t input = {x, y, w}, output;
        Chassis_Inverse(drives[i], &input, &wheels);
        Chassis_Forward(drives[i], &wheels, &output);
        assert(fabsf(input.vx_mps - output.vx_mps) < 1e-5f);
        assert(fabsf(input.vy_mps - output.vy_mps) < 1e-5f);
        assert(fabsf(input.wz_radps - output.wz_radps) < 1e-5f);
    }
}
