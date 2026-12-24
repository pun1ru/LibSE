#ifndef IMU_TEMP_CTRL_H
#define IMU_TEMP_CTRL_H

#include <stdint.h>

#include "bsp_pwm.h"
#include "pid.h"

/* IMU 加热温控：温度低于目标温度时用 PWM 加热，输出脉冲限制在 [0, output_max]。
 * 保护：
 *   1. 温度 >= cutoff_temp_c 硬关断并锁存，降到 cutoff_temp_c - cutoff_hysteresis_c 以下才恢复；
 *   2. 温度非有限值或超出 [sensor_min_c, sensor_max_c] 视为传感器无效，关断加热并复位 PID；
 *   3. enable 为 0 或定时器为空时不输出。 */

typedef enum {
    IMU_TEMP_DISABLED = 0U,     /* 温控开关关闭 */
    IMU_TEMP_RUNNING,           /* 正常闭环 */
    IMU_TEMP_OVER_TEMP,         /* 超温硬关断锁存 */
    IMU_TEMP_SENSOR_INVALID,    /* 温度读数无效 */
} IMUTempStatus_t;

typedef struct {
    float kp;
    float ki;
    float kd;
    float d_alpha;
    float sum_error_max;
    float output_max;           /* 定时器比较值上限 */
} IMUTempPIDParam_t;

typedef struct {
    BSP_Timer_Handle_t *timer;
    uint32_t channel;
} IMUTempPeriph_t;

typedef struct {
    float target_temp_c;
    float cutoff_temp_c;
    float cutoff_hysteresis_c;
    float sensor_min_c;
    float sensor_max_c;
    IMUTempPIDParam_t pid;
    uint8_t enable;
} IMUTempParam_t;

typedef struct {
    IMUTempPeriph_t periph;
    IMUTempParam_t param;
} IMUTempConfig_t;

typedef struct {
    IMUTempConfig_t config;
    PIDStruct pid;
    IMUTempStatus_t status;
    float temperature_c;
    float output_pulse;
    uint32_t update_count;
} IMUTempCtrl_t;

/* 只构造对象并启动 PWM，初始输出为 0 */
void IMUTemp_Init(IMUTempCtrl_t *ctrl, const IMUTempConfig_t *config);
/* 每周期喂当前温度（摄氏度），返回本周期输出脉冲 */
float IMUTemp_Update(IMUTempCtrl_t *ctrl, float temperature_c);

#endif
