/**
 * @file music_mardio.c
 * @author 3SE 马丢 lzq
 * @brief 蜂鸣器音乐播放实现 (经 bsp_pwm 接口)
 * @note  每音独立时长: play_music_notes()
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "music_mardio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_pwm.h"

#include <math.h>
#include <stddef.h>

/*--- 休止符判定阈值 ---*/
#define REST_NOTE_MIN  100   /* note >= 100 视为休止 */

/* 占空比 (千分比). 原实现 CCR=50/ARR=999 约 5%, 这里与 Buzzer_PlayPitch 一致用 50% */
#define MUSIC_DUTY_PERMILLE  500U

/**
 * @brief   将 mardio 音高编号转为频率
 * @param   note  音高编号 (62=中央C=261Hz)
 * @retval  频率 Hz
 */
static uint32_t note_to_hz(float note)
{
    /* 十二平均律: 261 * 2^((note-62)/12) */
    float hz = 261.0f * powf(2.0f, (note - 62.0f) / 12.0f);
    return (uint32_t)(hz + 0.5f);
}

/**
 * @brief   计算音符时长
 * @param   n    音符
 * @param   bpm  每分钟拍数 (0 表示无速度信息, 只能用 dur_ms)
 * @retval  时长 ms
 */
static uint32_t note_duration_ms(const MusicNote *n, uint16_t bpm)
{
    uint32_t d;
    uint32_t num;

    if (n->div == 0U || bpm == 0U) {
        return n->dur_ms;
    }
    /* 全音符 = 4 拍 = 240000/bpm ms; 附点 x1.5; 四舍五入 */
    d   = (uint32_t)bpm * n->div;
    num = (n->dot != 0U) ? 360000UL : 240000UL;
    return (num + d / 2U) / d;
}

static void play_score(const MusicNote* score, int len, uint16_t bpm)
{
    if (Buzzer_Tim == NULL) {
        Buzzer_InitDefault();
    }

    for (int i = 0; i < len; i++)
    {
        float    note   = score[i].note;
        uint32_t dur_ms = note_duration_ms(&score[i], bpm);

        if (note < REST_NOTE_MIN)
        {
            uint32_t hz = note_to_hz(note);
            if (hz > 0U)
            {
                /* 正常音符: 设频率, 开 PWM */
                BSP_PWM_SetFrequency(Buzzer_Tim, BUZZER_TIMER_CLOCK_HZ, hz);
                BSP_PWM_SetDutyPermille(Buzzer_Tim, Buzzer_Channel, MUSIC_DUTY_PERMILLE);
            }
            else
            {
                /* 极低音或无效 → 静音 */
                buzzer_off();
            }
        }
        else
        {
            /* 休止符: 关闭输出 */
            buzzer_off();
        }

        /* 等待指定时长 (ms → FreeRTOS ticks) */
        vTaskDelay(pdMS_TO_TICKS(dur_ms));
    }
    buzzer_off();
}

void play_music_notes(const MusicNote* score, int len)
{
    play_score(score, len, 0U);
}

void play_song(const Song* song)
{
    if (song == NULL || song->notes == NULL) {
        return;
    }
    play_score(song->notes, (int)song->len, song->bpm);
}

/*===========================================================================
 *  用法示例:
 *
 *  // 在 music_mardio.h 的 _MUSIC_KU 区定义乐谱, 然后:
 *  play_music_notes(Kyokorigyu, sizeof(Kyokorigyu) / sizeof(Kyokorigyu[0]));
 *===========================================================================*/
