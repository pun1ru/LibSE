#include "stir.h"

#include <math.h>
#include <string.h>

#define STIR_FULL_TURN_DEG   360.0f

/*--------------------------------------堵转检测--------------------------------------*/
/* 低速高扭矩累计计数，其余衰减；到上限置堵转，衰减到 0 才清除，避免在判据边缘抖动 */
static void Stir_DetectBlock(Stir_t *stir)
{
    StirObserver_t *obs = &stir->observer;
    const StirBlockParam_t *param = &stir->config.block;

    if (fabsf(obs->omega_dps) < param->speed_max_dps &&
        fabsf(obs->torque_nm) > param->torque_min_nm)
    {
        uint32_t count = (uint32_t)obs->block_count + param->count_up;
        obs->block_count = count > param->count_limit ? param->count_limit : (uint16_t)count;
    }
    else if (obs->block_count > param->count_down)
    {
        obs->block_count -= param->count_down;
    }
    else
    {
        obs->block_count = 0U;
    }

    if (obs->block_count >= param->count_limit)
    {
        obs->blocked = 1U;
    }
    else if (obs->block_count == 0U)
    {
        obs->blocked = 0U;
    }
}

/*--------------------------------------初始化--------------------------------------*/
void Stir_Init(Stir_t *stir, const StirConfig_t *config)
{
    memset(stir, 0, sizeof(*stir));
    stir->config = *config;
    stir->output_enable = config->output_enable;
    stir->state = STIR_PROTECTED;
    stir->bound = config->motor && config->can && Motor_BindCan(config->motor, config->can);
}

/*--------------------------------------输入层--------------------------------------*/
void Stir_Input(Stir_t *stir, const StirInput_t *input)
{
    stir->input = *input;
}

void Stir_Estimate(Stir_t *stir)
{
    Motor_t *motor = stir->config.motor;
    StirObserver_t *obs = &stir->observer;
    obs->valid = 0U;
    if (!motor) return;
    Motor_UpdateFeedbackStatus(motor);
    const Feedback_t fb = motor->feedback;
    /* 保护态会主动失能，但仍持续下发零位置速度帧取反馈。
     * 失能状态代表通信正常，必须保留观测，退出保护时才能据此重新使能。 */
    if (!motor->feedback_angle_valid ||
        (fb.status != MOTOR_ENABLED && fb.status != MOTOR_DISABLED)) return;

    const float sign = Motor_Direction(motor);
    obs->angle_deg = sign * fb.multi_angle_deg;
    obs->omega_dps = sign * fb.omega_rads * MOTOR_RAD_TO_DEG;
    obs->torque_nm = sign * fb.torque_nm;
    if (!isfinite(obs->angle_deg) || !isfinite(obs->omega_dps) || !isfinite(obs->torque_nm)) return;
    obs->valid = 1U;
    Stir_DetectBlock(stir);
}

static void Stir_ClearBlock(Stir_t *s)
{
    s->observer.block_count = 0U;
    s->observer.blocked = 0U;
}

/* 每次目标最多反退一次；再次卡住或超时锁存，禁止无限重试。 */
static void Stir_UpdateTarget(Stir_t *s, float step)
{
    const float angle = s->observer.angle_deg;
    const float error = fabsf(s->target_deg - angle);
    if (s->state == STIR_REVERSING)
    {
        s->fire_hold = !!s->input.fire_request;
        if (error < 4.0f)
        {
            s->target_deg = s->saved_target_deg;
            s->state = STIR_MOVING;
            Stir_ClearBlock(s);
        }
        else if (!s->recovery_left || s->observer.blocked) s->state = STIR_BLOCKED;
        else --s->recovery_left;
        return;
    }
    if (s->observer.blocked)
    {
        if (s->recovery_used || !s->config.reverse_ticks || s->state != STIR_MOVING)
        {
            s->state = STIR_BLOCKED;
            return;
        }
        s->recovery_used = 1U;
        s->recovery_left = s->config.reverse_ticks;
        s->saved_target_deg = s->target_deg;
        s->target_deg = angle + s->config.reverse_deg;
        s->state = STIR_REVERSING;
        Stir_ClearBlock(s);
        return;
    }
    s->state = error < s->config.arrive_deg ? STIR_LOCATED : STIR_MOVING;
    if (!s->input.fire_request) s->fire_hold = 0U;
    else if (!s->input.fire_allowed) s->fire_hold = 1U;
    else if (!s->fire_hold && s->state == STIR_LOCATED)
    {
        s->target_deg -= step;
        s->fire_hold = 1U;
        s->recovery_used = 0U;
        ++s->shot_count;
        s->state = STIR_MOVING;
    }
}

void Stir_Control(Stir_t *s)
{
    const StirConfig_t *cfg = &s->config;
    s->command_valid = false;
    const float step = cfg->pocket_count ? STIR_FULL_TURN_DEG / cfg->pocket_count : 0.0f;
    if (s->input.state == STIR_PROTECTED || !s->observer.valid || !cfg->motor ||
        !s->bound || cfg->motor->motorcmd.control_mode != MODE_POSITION ||
        !(cfg->speed_rad_s > 0 && isfinite(cfg->speed_rad_s)) || !isfinite(cfg->preset_deg) ||
        !(cfg->arrive_deg > 0 && cfg->arrive_deg < step / 2) || !cfg->block.count_limit ||
        !cfg->block.count_up || !cfg->block.count_down)
    {
        if (s->state != STIR_BLOCKED || s->input.state == STIR_PROTECTED)
            s->state = STIR_PROTECTED;
        s->fire_hold = !!s->input.fire_request;
        if (s->observer.valid) s->target_deg = s->observer.angle_deg;
        Stir_ClearBlock(s);
        return;
    }
    if (s->state == STIR_PROTECTED)
    {
        s->target_deg = cfg->preset_deg + step * roundf((s->observer.angle_deg - cfg->preset_deg) / step);
        s->fire_hold = !!s->input.fire_request;
        s->recovery_used = 1U; /* 对齐过程中不自动反退 */
        s->state = STIR_MOVING;
    }
    if (s->state != STIR_BLOCKED) Stir_UpdateTarget(s, step);
    if (s->state == STIR_BLOCKED) return;
    const float position = Motor_Direction(cfg->motor) * s->target_deg * MOTOR_DEG_TO_RAD;
    if (!isfinite(position) || !(fabsf(position) <= cfg->max_position_rad))
    {
        s->state = STIR_BLOCKED;
        return;
    }
    cfg->motor->motorcmd.position = position;
    cfg->motor->motorcmd.velocity = cfg->speed_rad_s;
    s->command_valid = true;
}
