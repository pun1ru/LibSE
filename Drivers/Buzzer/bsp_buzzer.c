#include "tim.h"
#include "bsp_buzzer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_pwm.h"

#include <math.h>
#include <stddef.h>

BSP_Timer_Handle_t *Buzzer_Tim;
uint32_t Buzzer_Channel;

void Buzzer_Init(BSP_Timer_Handle_t *BuzzerTim_, uint32_t Channel)
{
    Buzzer_Tim = BuzzerTim_;
    Buzzer_Channel = Channel;
    BSP_PWM_Start(Buzzer_Tim, Channel);
}

void Buzzer_InitDefault(void)
{
    Buzzer_Init(&htim12, TIM_CHANNEL_2);
}

void buzzer_off(void)
{
    BSP_PWM_SetDutyPermille(Buzzer_Tim, Buzzer_Channel, 0U);
}

void Buzzer_PlayPitch(uint8_t pitch)
{
    if (pitch == 0U) {
        buzzer_off();
        return;
    }

    float frequency = BUZZER_A4_FREQUENCY_HZ * powf(2.0f, ((float)pitch - 69.0f) / 12.0f);
    BSP_PWM_SetFrequency(Buzzer_Tim, BUZZER_TIMER_CLOCK_HZ, (uint32_t)(frequency + 0.5f));
    BSP_PWM_SetDutyPermille(Buzzer_Tim, Buzzer_Channel, 500U);
}

void Buzzer_PlayNotesV2(const MusicNoteV2_t *notes, uint32_t count)
{
    for (uint32_t i = 0U; i < count; ++i) {
        Buzzer_PlayPitch(notes[i].pitch);
        vTaskDelay(pdMS_TO_TICKS(notes[i].duration_ms));
    }
    buzzer_off();
}

void Buzzer_BeepOnce(void)
{
    static const MusicNoteV2_t note = {69U, 100U};

    if (Buzzer_Tim == NULL) {
        Buzzer_InitDefault();
    }
    Buzzer_PlayNotesV2(&note, 1U);
}
