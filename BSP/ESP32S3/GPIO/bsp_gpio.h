#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdint.h>

#include "driver/gpio.h"
#include "bsp_compat.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ESP32-S3 没有端口概念，用 GPIO 编号表示一个引脚 */
typedef struct {
    gpio_num_t num;
} BSP_GPIO_Pin_t;

typedef struct {
    BSP_GPIO_Pin_t pin;
    gpio_mode_t mode;        /* GPIO_MODE_INPUT / OUTPUT / OUTPUT_OD / INPUT_OUTPUT ... */
    gpio_pull_mode_t pull;   /* GPIO_FLOATING / PULLUP_ONLY / PULLDOWN_ONLY ... */
    gpio_int_type_t intr;    /* 外部中断触发方式，GPIO_INTR_DISABLE 表示不用 */
} BSP_GPIO_Config_t;

typedef enum {
    BSP_GPIO_LEVEL_LOW = 0,
    BSP_GPIO_LEVEL_HIGH = 1
} BSP_GPIO_Level_t;

typedef struct {
    BSP_GPIO_Pin_t pin;
    BSP_GPIO_Level_t active_level;
} GpioInstance_t;

/* 外部中断回调，在中断里执行，保持简短 */
typedef void (*BSP_GPIO_ExtiCallback_t)(void *context);

/* ESP32-S3 的 GPIO 时钟常开，这里只检查引脚是否合法，保持与 H7 接口一致 */
BSP_StatusTypeDef BSP_GPIO_EnableClock(const BSP_GPIO_Pin_t *pin);

BSP_StatusTypeDef BSP_GPIO_Init(const BSP_GPIO_Config_t *config);
BSP_StatusTypeDef BSP_GPIO_DeInit(const BSP_GPIO_Pin_t *pin);

void BSP_GPIO_Write(const BSP_GPIO_Pin_t *pin, BSP_GPIO_Level_t level);
BSP_GPIO_Level_t BSP_GPIO_Read(const BSP_GPIO_Pin_t *pin);
void BSP_GPIO_Toggle(const BSP_GPIO_Pin_t *pin);

/* 给已按 intr 配置好的引脚挂回调；第一次调用时安装 GPIO ISR 服务 */
BSP_StatusTypeDef BSP_GPIO_ExtiAttach(const BSP_GPIO_Pin_t *pin,
                                      BSP_GPIO_ExtiCallback_t callback,
                                      void *context);
void BSP_GPIO_ExtiClear(uint16_t pin);   /* 关闭该引脚中断 */
void BSP_GPIO_ExtiHandle(uint16_t pin);  /* 手动触发已挂的回调 */

#ifdef __cplusplus
}
#endif

#endif
