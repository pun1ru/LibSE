#ifndef KRAB_H
#define KRAB_H

/* 车体系：X 向前，Y 向左，绕 Z 逆时针为正。 */
typedef enum {
    KRAB_PROTECTED = 0,
    KRAB_NORMAL
} KrabState_t;

typedef enum {
    KRAB_FL = 0, KRAB_FR, KRAB_BR, KRAB_BL, KRAB_WHEEL_COUNT
} KrabWheel_t;

typedef struct {
    float wheel_radius_m;
    float half_length_m;
    float half_width_m;
    float gear_ratio;  /* 电机转速 / 轮速 */
} KrabConfig_t;

typedef struct {
    KrabState_t state;
    float vx_mps;
    float vy_mps;
    float wz_radps;
} KrabInput_t;

typedef struct {
    KrabConfig_t config;
    KrabInput_t input;
    float target_rpm[KRAB_WHEEL_COUNT];  /* 电机轴目标，不直接下发 */
} Krab_t;

void Krab_Init(Krab_t *krab, const KrabConfig_t *config);
void Krab_Input(Krab_t *krab, const KrabInput_t *input);
void Krab_Run(Krab_t *krab);

#endif
