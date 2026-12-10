#include "steer.h"

static const BSP_GPIO_Config_t steer_input[STEER_BLOCK_FLAG_COUNT] = {
    {
        .pin = {GPIOA, GPIO_PIN_0},
        .mode = GPIO_MODE_INPUT,
        .pull = GPIO_NOPULL,
        .speed = GPIO_SPEED_FREQ_LOW,
        .alternate = 0U,
    },
    {
        .pin = {GPIOA, GPIO_PIN_2},
        .mode = GPIO_MODE_INPUT,
        .pull = GPIO_NOPULL,
        .speed = GPIO_SPEED_FREQ_LOW,
        .alternate = 0U,
    },
    {
        .pin = {GPIOE, GPIO_PIN_9},
        .mode = GPIO_MODE_INPUT,
        .pull = GPIO_NOPULL,
        .speed = GPIO_SPEED_FREQ_LOW,
        .alternate = 0U,
    },
    {
        .pin = {GPIOE, GPIO_PIN_13},
        .mode = GPIO_MODE_INPUT,
        .pull = GPIO_NOPULL,
        .speed = GPIO_SPEED_FREQ_LOW,
        .alternate = 0U,
    },
};

void steer_init(Steer_t *steer)
{
    if (steer == NULL) {
        return;
    }
    for (uint8_t i = 0U; i < STEER_BLOCK_FLAG_COUNT; ++i) {
        steer->block_flag[i] = 0U;
        (void)BSP_GPIO_Init(&steer_input[i]);
    }
}

void steer_run(Steer_t *steer)
{
    if (steer == NULL) {
        return;
    }
    for (uint8_t i = 0U; i < STEER_BLOCK_FLAG_COUNT; ++i) {
        steer->block_flag[i] = (uint8_t)BSP_GPIO_Read(&steer_input[i].pin);
    }
}
