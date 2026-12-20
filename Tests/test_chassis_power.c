#include "../Algorithm/Control/Power/chassis_power.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>

int main(void)
{
    const ChassisEnergyConfig_t energy = {18, 10, 15, 100, 24, 100};
    ChassisEnergyFeedback_t cap = {24, 100, true};
    assert(ChassisEnergy_Budget(&energy, &cap, 110, 50) == 100);
    assert(ChassisEnergy_Budget(&energy, &cap, 201, 50) == 50);
    cap.voltage_v = 12;
    assert(ChassisEnergy_Budget(&energy, &cap, 150, 50) == 15);
    cap.voltage_v = NAN;
    assert(ChassisEnergy_Budget(&energy, &cap, 150, 50) == 50);
    cap.voltage_v = 20;
    cap.sample_ms = UINT32_MAX - 5U;
    assert(ChassisEnergy_Budget(&energy, &cap, 5, 50) == 70);
    cap.valid = false;
    assert(ChassisEnergy_Budget(&energy, &cap, 5, 50) == 50);

    const ChassisPowerModel_t model = CHASSIS_POWER_M3508_INIT;
    const ChassisAllocationConfig_t cfg = {200, 2000};
    float rpm[4] = {0}, target[4] = {0}, current[4] = {10000, 10000, 10000, 10000};
    ChassisPowerResult_t r = ChassisPower_Limit(&model, &cfg, rpm, target, current, 42);
    assert(r.error_weight == 0 && fabsf(r.allocated_w[0] - 10) < 0.001f);
    target[0] = 1100;
    r = ChassisPower_Limit(&model, &cfg, rpm, target, current, 22);
    assert(r.error_weight == 0.5f && fabsf(r.allocated_w[0] - 12.5f) < 0.001f);
    target[0] = 3000;
    r = ChassisPower_Limit(&model, &cfg, rpm, target, current, 42);
    assert(r.error_weight == 1 && r.scale[0] == 1 && fabsf(r.allocated_w[1] - 5) < 0.001f);
    for (unsigned n = 0; n < 10000; ++n) {
        float fixed = 0, actual = 0;
        for (unsigned i = 0; i < 4; ++i) {
            rpm[i] = rand() % 16001 - 8000;
            target[i] = rpm[i] + rand() % 2001 - 1000;
            current[i] = rand() % 32001 - 16000;
            fixed += model.idle_w + model.speed_loss * rpm[i] * rpm[i];
        }
        const float budget = rand() % 200;
        r = ChassisPower_Limit(&model, &cfg, rpm, target, current, budget);
        for (unsigned i = 0; i < 4; ++i) {
            assert(r.scale[i] >= 0 && r.scale[i] <= 1);
            const float output = current[i] * r.scale[i];
            actual += model.current_loss * output * output + fmaxf(0, model.torque_coeff * output * rpm[i]);
        }
        assert(fabsf(fixed + actual - r.limited_w) < 0.001f);
        assert(fabsf(r.limited_w - fmaxf(fixed, fminf(r.predicted_w, budget))) < 0.001f);
    }
}
