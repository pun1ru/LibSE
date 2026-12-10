#ifndef STEER_H
#define STEER_H

#include <stdint.h>

#include "bsp_gpio.h"

#define STEER_BLOCK_FLAG_COUNT 4U

/*
 * Steer module instance.
 * block_flag stores the latest photogate levels in PA0/PA2/PE9/PE13 order.
 */
typedef struct {
    volatile uint8_t block_flag[STEER_BLOCK_FLAG_COUNT];
} Steer_t;

void steer_init(Steer_t *steer);
void steer_run(Steer_t *steer);

#endif
