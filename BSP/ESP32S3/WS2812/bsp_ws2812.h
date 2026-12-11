#ifndef BSP_WS2812_H
#define BSP_WS2812_H

#include <stdint.h>

#include "../../bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ESP32-S3 板载单颗 WS2812：固定使用 GPIO48，由 RMT 产生 800 kHz 时序。 */
#define BSP_WS2812_GPIO_NUM  48

/* 创建并启用 RMT 通道，随后把灯清零。重复调用直接返回 BSP_OK。 */
BSP_StatusTypeDef BSP_WS2812_Init(void);

/* 设置单颗灯颜色，参数顺序为 RGB；驱动会按 WS2812 的 GRB 顺序发送。 */
BSP_StatusTypeDef BSP_WS2812_SetColor(uint8_t red, uint8_t green, uint8_t blue);
BSP_StatusTypeDef BSP_WS2812_Clear(void);

/* 释放 RMT 编码器和通道。 */
void BSP_WS2812_DeInit(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_WS2812_H */
