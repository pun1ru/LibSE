#ifndef BSP_WIFI_H
#define BSP_WIFI_H

#include <stdint.h>

#include "../bsp_compat.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ESP32-S3 WiFi BSP：STA 模式，连接路由器，断线自动重连。
 * 只负责连上网并给出 IP；TCP、UDP、HTTP 等由上层用 lwIP socket 自己写。
 * 与蓝牙共存时共用 2.4G 射频，ESP-IDF 会自动分时，吞吐都会下降。
 */
#define BSP_WIFI_SSID_MAX      32U
#define BSP_WIFI_PASSWORD_MAX  64U

typedef enum {
    BSP_WIFI_DISCONNECTED = 0,
    BSP_WIFI_CONNECTING,
    BSP_WIFI_CONNECTED          /* 已连上路由器并拿到 IP */
} BSP_WiFi_State_t;

/* 回调在系统事件任务里执行，保持简短；ip 为网络字节序的 IPv4，未连接时为 0 */
typedef void (*BSP_WiFi_StateCallback_t)(void *context, BSP_WiFi_State_t state, uint32_t ip);

typedef struct {
    const char *ssid;
    const char *password;               /* NULL 或空串表示开放网络 */
    uint8_t max_retry;                  /* 连续失败多少次后放弃，0 表示一直重连 */
    BSP_WiFi_StateCallback_t on_state;  /* 可为 NULL */
    void *context;
} BSP_WiFi_Config_t;

/* 初始化并开始连接，立即返回，结果走回调。必须先 nvs_flash_init。重复调用返回 BSP_ERROR */
BSP_StatusTypeDef BSP_WiFi_Init(const BSP_WiFi_Config_t *config);
void BSP_WiFi_Deinit(void);

BSP_WiFi_State_t BSP_WiFi_GetState(void);
uint32_t BSP_WiFi_GetIp(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_WIFI_H */
