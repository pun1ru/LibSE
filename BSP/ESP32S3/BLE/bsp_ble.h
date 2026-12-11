#ifndef BSP_BLE_H
#define BSP_BLE_H

#include <stdint.h>

#include "../bsp_compat.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ESP32-S3 蓝牙 BSP（BLE，NimBLE 主机，只做外设：广播，被手机或电脑连接）。
 *
 * 提供一个透传服务，形状与 UART 的 BindRx / Transmit 一致：
 *   服务 UUID      6E400001-B5A3-F393-E0A9-E50E24DCCA9E（Nordic UART 约定，通用串口调试 App 能直接连）
 *   RX 特征 0002   主机写入，数据交给 on_receive
 *   TX 特征 0003   通知，BSP_BLE_Transmit 发出的数据
 *
 * 回调在 NimBLE 主机任务里执行，不是中断；data 只在回调期间有效。
 */
#define BSP_BLE_DEVICE_NAME_MAX  29U   /* 广播包里名字最长 29 字节 */
#define BSP_BLE_MAX_PAYLOAD      244U  /* 单次发送上限，取决于协商的 MTU，超出会被拆包 */

typedef void (*BSP_BLE_RxCallback_t)(void *context, const uint8_t *data, uint16_t size);
/* connected 非 0 表示已连接；断开后 BSP 会自动重新广播 */
typedef void (*BSP_BLE_StateCallback_t)(void *context, uint8_t connected);

typedef struct {
    const char *device_name;            /* NULL 时用 "station" */
    BSP_BLE_RxCallback_t on_receive;    /* 可为 NULL，表示只发不收 */
    BSP_BLE_StateCallback_t on_state;   /* 可为 NULL */
    void *context;
} BSP_BLE_Config_t;

/* 初始化蓝牙控制器和 NimBLE 主机并开始广播。必须先 nvs_flash_init。重复调用返回 BSP_ERROR */
BSP_StatusTypeDef BSP_BLE_Init(const BSP_BLE_Config_t *config);
void BSP_BLE_Deinit(void);

/* 向已连接且打开了通知的主机发送。未连接返回 BSP_BUSY，参数无效或过长返回 BSP_ERROR */
BSP_StatusTypeDef BSP_BLE_Transmit(const uint8_t *data, uint16_t size);

uint8_t BSP_BLE_IsConnected(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BLE_H */
