#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H
#include "stm32h7xx_hal.h"
#include <stdint.h>

#define BUZZER_TIMER_CLOCK_HZ 240000000U
#define BUZZER_A4_FREQUENCY_HZ 440.0f

typedef struct {
    uint8_t pitch;       /* MIDI pitch; 0 is rest, 69 is A4. */
    uint16_t duration_ms;
} MusicNoteV2_t;

extern TIM_HandleTypeDef *Buzzer_Tim;
extern uint32_t Buzzer_Channel;

void Buzzer_Init(TIM_HandleTypeDef *BuzzerTim_, uint32_t Channel);
/* Init with the board's default buzzer timer/channel (TIM12 CH2); no arguments. */
void Buzzer_InitDefault(void);
void buzzer_off(void);
void Buzzer_PlayPitch(uint8_t pitch);
void Buzzer_PlayNotesV2(const MusicNoteV2_t *notes, uint32_t count);
/* Call from a task after the scheduler starts; blocks for 100 ms. */
void Buzzer_BeepOnce(void);

#endif
