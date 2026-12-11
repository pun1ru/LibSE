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
#include "sdkconfig.h"

#define BSP_BLE_DEVICE_NAME_MAX  29U   /* 广播包里名字最长 29 字节 */
/* 单次写入和单次通知的最大字节数：协商的 ATT MTU 最大为 sdkconfig 里的首选 MTU，扣掉 3 字节包头 */
#define BSP_BLE_MAX_PAYLOAD      ((uint16_t)(CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU - 3))
/* 发送缓冲：Transmit 把整块数据放进来，再按当前 MTU 拆成多个通知，所以一帧可以大于 MTU */
#define BSP_BLE_TX_RING_SIZE     512U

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

/*
 * 发送一块数据（字节流，按顺序送达，会被拆成多个通知）。
 * 要么整块放进发送缓冲，要么一个字节也不放，所以不会把半帧留在流里。
 * 返回值：BSP_OK 已放进缓冲；BSP_BUSY 未连接、对方没打开通知或缓冲放不下，可以稍后重试；
 *         BSP_ERROR 参数无效，或 size 大于 BSP_BLE_TX_RING_SIZE。
 * Transmit 和 Poll 必须在同一个任务里调用（它们不加锁），不要在回调里调用。
 */
BSP_StatusTypeDef BSP_BLE_Transmit(const uint8_t *data, uint16_t size);

/* 把发送缓冲里还没送出的数据按 MTU 发出去。Transmit 内部会调一次，周期任务也应调用它排空缓冲 */
void BSP_BLE_Poll(void);

uint8_t BSP_BLE_IsConnected(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BLE_H */
