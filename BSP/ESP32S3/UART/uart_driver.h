#ifndef UART_DRIVER_H
#define UART_DRIVER_H

#include "driver/gpio.h"
#include "driver/uart.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "bsp_compat.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ESP32-S3 版 UART BSP，接口、结构体字段和调用顺序与 STM32H7 版一致：
 *   UART_Register -> UART_BindRx / UART_BindTx -> UART_StartReceiveEx
 *
 * 实现差异：
 *   - H7 用 ReceiveToIdle + DMA 双缓冲；这里用 ESP-IDF UART 驱动的事件队列，
 *     UART_DATA 事件（接收超时或 FIFO 满）对应一包结束，由内部接收任务读出后调用 on_receive。
 *   - 因此 on_receive / on_error 在接收任务里执行，不是中断。可以调用 FreeRTOS 普通接口，
 *     但仍应保持简短，data 只在回调期间有效。
 *   - 发送把数据拷进驱动的发送环形缓冲后立即返回（BSP_OK），不是 DMA，没有 tx_busy 长时间占用。
 */
#define UART_DMA_BUFFER_SIZE       256U
#define UART_TX_BUFFER_SIZE        UART_DMA_BUFFER_SIZE
#define UART_MAX_INSTANCES         3U   /* ESP32-S3 共 UART0~2 */
#define UART_MONITOR_RETRY_MS      10U
#define UART_MONITOR_TX_TIMEOUT_MS 50U
#define UART_RX_TASK_STACK         3072U
#define UART_RX_TASK_PRIORITY      (configMAX_PRIORITIES - 3)
#define UART_RX_IDLE_SYMBOLS       10U  /* 无数据超过 N 个字符时间算一包结束 */

/* 对应 H7 的 UART_HandleTypeDef：这里描述端口、引脚和波特率 */
typedef struct {
    uart_port_t port;
    gpio_num_t tx_pin;
    gpio_num_t rx_pin;
    uint32_t baudrate;
} UART_HandleTypeDef;

typedef struct {
    volatile uint16_t last_rx_size;
    volatile uint8_t last_rx_event;
    volatile uint32_t rx_event_count;
    volatile uint32_t rx_error_count;
    volatile uint32_t rx_overflow_count;
    volatile uint32_t tx_error_count;
    volatile uint32_t rx_restart_attempts;
    volatile uint32_t rx_restart_failures;
    volatile uint32_t tx_timeout_count;
    volatile uint32_t last_error_code;
    volatile uint32_t last_error_tick;
    volatile uint32_t last_restart_tick;
    volatile uint32_t tx_start_tick;
} UartMonitor_t;

void UartMonitor_Reset(UartMonitor_t *monitor);
void UartMonitor_RecordRx(UartMonitor_t *monitor, uint16_t size,
                          uint8_t event);
void UartMonitor_RecordRxError(UartMonitor_t *monitor);
void UartMonitor_RecordRxOverflow(UartMonitor_t *monitor);
void UartMonitor_RecordTxError(UartMonitor_t *monitor);
uint16_t UartMonitor_GetLastRxSize(const UartMonitor_t *monitor);
uint8_t UartMonitor_GetLastRxEvent(const UartMonitor_t *monitor);
/* 周期调用：接收任务停止后自动重启，发送长期未完成时清掉忙标志。 */
void UART_MonitorPoll(void);

/* 接收回调：在接收任务里执行，data 只在回调期间有效（下一包会覆盖这块缓冲），要保留的自己拷走 */
typedef void (*UartRxCallback_t)(void *context, const uint8_t *data,
                                 uint16_t size);
/* 接收出错回调：驱动已经清空接收缓冲，回调只需清掉解析器的半包状态 */
typedef void (*UartErrorCallback_t)(void *context);

struct UartInstance;
/* 发送回调：由发送任务按周期调用，在任务里整理数据，再用 uart 调 UART_TransmitDMAEx 发出去
 * 返回 BSP_BUSY 说明上一帧还在发，回调自己决定丢帧还是下个周期重发 */
typedef void (*UartTxCallback_t)(void *context, struct UartInstance *uart);

typedef struct UartInstance {
    UART_HandleTypeDef *huart;
    uint8_t *rx_buffer[2];      /* 与 H7 保持一致；本实现只使用 rx_buffer[0] */
    uint8_t *tx_buffer;
    uint16_t rx_capacity;
    uint8_t active_buffer;
    UartRxCallback_t on_receive;
    UartErrorCallback_t on_error;
    void *rx_context;
    UartTxCallback_t on_transmit;
    void *tx_context;

    volatile uint8_t rx_started;
    volatile uint8_t rx_auto_restart;
    volatile uint8_t tx_busy;
    volatile uint8_t registered;
    uint8_t instance_index;
    uint8_t rx_byte;            /* 与 H7 保持一致，本实现不使用 */
    UartMonitor_t monitor;

    /* ESP32-S3 内部使用 */
    QueueHandle_t event_queue;
    TaskHandle_t rx_task;
    volatile uint8_t rx_stop;
} UartInstance_t;

/* Registration assigns internal buffers. */
void UART_Register(UartInstance_t *uart);
void UART_Unregister(UartInstance_t *uart);

/* 绑定接收回调，一个串口只挂一个解析器，已经绑过返回 pdFAIL
 * 应在 UART_Register 之后、UART_StartReceiveEx 之前调用 */
BaseType_t UART_BindRx(UartInstance_t *uart, UartRxCallback_t on_receive,
                       UartErrorCallback_t on_error, void *context);

/* 绑定发送回调，一个串口只挂一个发送方，已经绑过返回 pdFAIL
 * 应在 UART_Register 之后调用；回调由发送任务经 UART_DispatchTx 调用 */
BaseType_t UART_BindTx(UartInstance_t *uart, UartTxCallback_t on_transmit, void *context);
/* 调一次这个口绑定的发送回调，没绑就什么都不做，由发送任务按周期调用 */
void UART_DispatchTx(UartInstance_t *uart);

/* 安装驱动并启动接收任务。旧的 void 入口保留。 */
BSP_StatusTypeDef UART_StartReceiveEx(UartInstance_t *uart);
void UART_StartReceive(UartInstance_t *uart);
BSP_StatusTypeDef UART_StopReceive(UartInstance_t *uart);

/* 发送。名字沿用 H7 的 DMA 接口；这里写入驱动发送缓冲后立即返回。
 * Ex 版本返回状态码，缓冲放不下返回 BSP_BUSY。 */
BSP_StatusTypeDef UART_TransmitDMAEx(UartInstance_t *uart,
                                     const uint8_t *data,
                                     uint16_t size);
void UART_TransmitDMA(UartInstance_t *uart, const uint8_t *data,
                      uint16_t size);

/* Optional diagnostics for monitor tasks. */
uint16_t UART_GetLastRxSize(const UartInstance_t *uart);
uint8_t UART_GetLastRxEvent(const UartInstance_t *uart);
void UART_ResetStats(UartInstance_t *uart);

#ifdef __cplusplus
}
#endif

#endif /* UART_DRIVER_H */
