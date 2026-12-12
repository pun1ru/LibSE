#ifndef BSP_PWM_H
#define BSP_PWM_H

#include "../bsp_handles.h"
#include "stm32h7xx_hal.h"

/* Call MX_TIMx_Init first. Duty is in 0..1000 permille. */
void BSP_PWM_Start(BSP_Timer_Handle_t *htim, uint32_t channel);
void BSP_PWM_Stop(BSP_Timer_Handle_t *htim, uint32_t channel);
void BSP_PWM_SetPulse(BSP_Timer_Handle_t *htim, uint32_t channel, uint32_t pulse);
void BSP_PWM_SetDutyPermille(BSP_Timer_Handle_t *htim, uint32_t channel,
                             uint16_t duty_permille);
void BSP_PWM_SetFrequency(BSP_Timer_Handle_t *htim, uint32_t timer_clock_hz,
                          uint32_t frequency_hz);

#endif
