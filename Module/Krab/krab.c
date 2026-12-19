#include "krab.h"
#include <math.h>
#include <stddef.h>

void Krab_Init(Krab_t *krab, const KrabConfig_t *config)
{
    if (!krab) return;
    /* 参考工程 Krab 的轮径、半轴距、半轮距和 3508 减速比。 */
    const KrabConfig_t defaults = {0.076f, 0.200f, 0.200f, 19.0f};
    *krab = (Krab_t){.config = config ? *config : defaults};
}

void Krab_Input(Krab_t *krab, const KrabInput_t *input)
{
    if (!krab) return;
    krab->input = input ? *input : (KrabInput_t){.state = KRAB_PROTECTED};
}

void Krab_Run(Krab_t *krab)
{
    if (!krab) return;
    const KrabConfig_t *cfg = &krab->config;
    const KrabInput_t *cmd = &krab->input;
    float *rpm = krab->target_rpm;
    for (unsigned i = 0; i < KRAB_WHEEL_COUNT; ++i) rpm[i] = 0.0f;
    if (cmd->state != KRAB_NORMAL || !(cfg->wheel_radius_m > 0.0f) ||
        !(cfg->gear_ratio > 0.0f) || !(cfg->half_length_m > 0.0f) ||
        !(cfg->half_width_m > 0.0f)) return;

    /* 左右电机镜像安装，轮序与参考工程 Krab 一致。 */
    const float scale = 9.54929659f * cfg->gear_ratio / cfg->wheel_radius_m;
    const float x = cmd->vx_mps * scale;
    const float y = cmd->vy_mps * scale;
    const float r = cmd->wz_radps * (cfg->half_length_m + cfg->half_width_m) * scale;
    if (!isfinite(x) || !isfinite(y) || !isfinite(r)) return;
    rpm[KRAB_FL] = -x + y + r;
    rpm[KRAB_FR] =  x + y + r;
    rpm[KRAB_BR] =  x - y + r;
    rpm[KRAB_BL] = -x - y + r;
}
