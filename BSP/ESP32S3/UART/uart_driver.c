#include "uart_driver.h"

#include "bsp_timer.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"

static const char *TAG = "bsp_uart";

#define UART_DRIVER_RX_RING   1024
#define UART_DRIVER_TX_RING   1024
#define UART_DRIVER_EVT_QUEUE 20
#define UART_RX_POLL_MS       20U
#define UART_RX_STOP_WAIT_MS  200U

void UartMonitor_Reset(UartMonitor_t *monitor)
{
    monitor->last_rx_size = 0U;
    monitor->last_rx_event = 0U;
    monitor->rx_event_count = 0U;
    monitor->rx_error_count = 0U;
    monitor->rx_overflow_count = 0U;
    monitor->tx_error_count = 0U;
    monitor->rx_restart_attempts = 0U;
    monitor->rx_restart_failures = 0U;
    monitor->tx_timeout_count = 0U;
    monitor->last_error_code = 0U;
    monitor->last_error_tick = 0U;
    monitor->last_restart_tick = 0U;
    monitor->tx_start_tick = 0U;
}

void UartMonitor_RecordRx(UartMonitor_t *monitor, uint16_t size,
                          uint8_t event)
{
    monitor->last_rx_size = size;
    monitor->last_rx_event = event;
    monitor->rx_event_count++;
}

void UartMonitor_RecordRxError(UartMonitor_t *monitor)
{
    if (monitor != NULL) {
        monitor->rx_error_count++;
    }
}

void UartMonitor_RecordRxOverflow(UartMonitor_t *monitor)
{
    if (monitor != NULL) {
        monitor->rx_overflow_count++;
    }
}

void UartMonitor_RecordTxError(UartMonitor_t *monitor)
{
    if (monitor != NULL) {
        monitor->tx_error_count++;
    }
}

uint16_t UartMonitor_GetLastRxSize(const UartMonitor_t *monitor)
{
    return (monitor != NULL) ? monitor->last_rx_size : 0U;
}

uint8_t UartMonitor_GetLastRxEvent(const UartMonitor_t *monitor)
{
    return (monitor != NULL) ? monitor->last_rx_event : 0U;
}

static uint8_t uart_rx_buf[UART_MAX_INSTANCES][UART_DMA_BUFFER_SIZE];
static uint8_t uart_tx_buf[UART_MAX_INSTANCES][UART_TX_BUFFER_SIZE];

static UartInstance_t *uart_registry[UART_MAX_INSTANCES];
static uint8_t uart_registry_count;
/* 每个端口的 ESP-IDF 驱动是否已安装；驱动按端口号，不按实例 */
static uint8_t uart_driver_ready[UART_NUM_MAX];

static void UART_AttachBuffers(UartInstance_t *uart, uint8_t index)
{
    uart->instance_index = index;
    uart->rx_buffer[0] = uart_rx_buf[index];
    uart->rx_buffer[1] = NULL;
    uart->tx_buffer = uart_tx_buf[index];
    uart->rx_capacity = UART_DMA_BUFFER_SIZE;
    uart->active_buffer = 0U;
    uart->registered = 1U;
}

void UART_Register(UartInstance_t *uart)
{
    uint8_t i;
    uint8_t index;

    if (uart == NULL || uart->huart == NULL) {
        return;
    }

    /* 重复登记同一个对象或同一个端口时复用原来的缓冲 */
    for (i = 0U; i < uart_registry_count; ++i) {
        if (uart_registry[i] == uart ||
            (uart_registry[i] != NULL &&
             uart_registry[i]->huart->port == uart->huart->port)) {
            index = uart_registry[i]->instance_index;
            uart_registry[i] = uart;
            UART_AttachBuffers(uart, index);
            return;
        }
    }

    index = UART_MAX_INSTANCES;
    for (i = 0U; i < uart_registry_count; ++i) {
        if (uart_registry[i] == NULL) {
            index = i;
            break;
        }
    }
    if (index == UART_MAX_INSTANCES) {
        if (uart_registry_count >= UART_MAX_INSTANCES) {
            return;
        }
        index = uart_registry_count++;
    }

    uart_registry[index] = uart;
    UART_AttachBuffers(uart, index);
    uart->rx_started = 0U;
    uart->rx_auto_restart = 0U;
    uart->tx_busy = 0U;
    uart->rx_byte = 0U;
    uart->event_queue = NULL;
    uart->rx_task = NULL;
    uart->rx_stop = 0U;
    UartMonitor_Reset(&uart->monitor);
}

void UART_Unregister(UartInstance_t *uart)
{
    uint8_t i;

    if (uart == NULL) {
        return;
    }

    (void)UART_StopReceive(uart);

    for (i = 0U; i < uart_registry_count; ++i) {
        if (uart_registry[i] == uart) {
            uart_registry[i] = NULL;
            while (uart_registry_count != 0U &&
                   uart_registry[uart_registry_count - 1U] == NULL) {
                uart_registry_count--;
            }
            uart->registered = 0U;
            uart->rx_started = 0U;
            uart->rx_auto_restart = 0U;
            uart->tx_busy = 0U;
            return;
        }
    }
}

BaseType_t UART_BindRx(UartInstance_t *uart, UartRxCallback_t on_receive,
                       UartErrorCallback_t on_error, void *context)
{
    if (uart == NULL || on_receive == NULL || uart->on_receive != NULL) {
        return pdFAIL;
    }

    uart->on_receive = on_receive;
    uart->on_error = on_error;
    uart->rx_context = context;
    return pdPASS;
}

BaseType_t UART_BindTx(UartInstance_t *uart, UartTxCallback_t on_transmit, void *context)
{
    if (uart == NULL || on_transmit == NULL || uart->on_transmit != NULL) {
        return pdFAIL;
    }

    uart->on_transmit = on_transmit;
    uart->tx_context = context;
    return pdPASS;
}

void UART_DispatchTx(UartInstance_t *uart)
{
    if (uart != NULL && uart->registered != 0U && uart->on_transmit != NULL) {
        uart->on_transmit(uart->tx_context, uart);
    }
}

/* ---------------------------------------------------------------- 接收任务 */

static void UART_HandleError(UartInstance_t *uart, uint32_t code)
{
    uart->monitor.last_error_code = code;
    uart->monitor.last_error_tick = BSP_Timer_GetTickMs();
    UartMonitor_RecordRxError(&uart->monitor);
    if (uart->on_error != NULL) {
        uart->on_error(uart->rx_context);
    }
}

static void UART_RxTask(void *arg)
{
    UartInstance_t *uart = (UartInstance_t *)arg;
    uart_port_t port = uart->huart->port;
    uart_event_t event;

    while (uart->rx_stop == 0U) {
        if (xQueueReceive(uart->event_queue, &event,
                          pdMS_TO_TICKS(UART_RX_POLL_MS)) != pdTRUE) {
            continue;
        }

        switch (event.type) {
        case UART_DATA: {
            size_t size = event.size;
            int got;

            if (size == 0U) {
                break;
            }
            if (size > uart->rx_capacity) {
                /* 一包比缓冲大：丢掉并记账，与 H7 的溢出处理一致 */
                size_t left = size;
                while (left != 0U) {
                    size_t n = left < uart->rx_capacity ? left : uart->rx_capacity;
                    int r = uart_read_bytes(port, uart->rx_buffer[0], n, 0);
                    if (r <= 0) {
                        break;
                    }
                    left -= (size_t)r;
                }
                UartMonitor_RecordRx(&uart->monitor, (uint16_t)size,
                                     (uint8_t)event.type);
                UartMonitor_RecordRxOverflow(&uart->monitor);
                break;
            }
            got = uart_read_bytes(port, uart->rx_buffer[0], size, 0);
            if (got <= 0) {
                break;
            }
            UartMonitor_RecordRx(&uart->monitor, (uint16_t)got,
                                 (uint8_t)event.type);
            if (uart->on_receive != NULL) {
                uart->on_receive(uart->rx_context, uart->rx_buffer[0],
                                 (uint16_t)got);
            }
            break;
        }
        case UART_FIFO_OVF:
        case UART_BUFFER_FULL:
            /* 溢出后缓冲里是半包，清空并让解析器丢掉半包状态 */
            uart_flush_input(port);
            xQueueReset(uart->event_queue);
            UART_HandleError(uart, (uint32_t)event.type);
            break;
        case UART_FRAME_ERR:
        case UART_PARITY_ERR:
            UART_HandleError(uart, (uint32_t)event.type);
            break;
        default:
            break;
        }
    }

    uart->rx_task = NULL;
    vTaskDelete(NULL);
}

BSP_StatusTypeDef UART_StartReceiveEx(UartInstance_t *uart)
{
    uart_port_t port;
    char name[16];

    if (uart == NULL || uart->registered == 0U || uart->huart == NULL ||
        uart->rx_capacity == 0U || uart->rx_buffer[0] == NULL ||
        uart->huart->port >= UART_NUM_MAX) {
        return BSP_ERROR;
    }

    port = uart->huart->port;
    uart->rx_auto_restart = 1U;
    if (uart->rx_started != 0U) {
        return BSP_OK;
    }

    if (uart_driver_ready[port] == 0U) {
        uart_config_t cfg = {
            .baud_rate = (int)uart->huart->baudrate,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };

        if (uart_param_config(port, &cfg) != ESP_OK ||
            uart_set_pin(port, uart->huart->tx_pin, uart->huart->rx_pin,
                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK ||
            uart_driver_install(port, UART_DRIVER_RX_RING, UART_DRIVER_TX_RING,
                                UART_DRIVER_EVT_QUEUE, &uart->event_queue,
                                0) != ESP_OK) {
            ESP_LOGE(TAG, "uart%d install failed", (int)port);
            return BSP_ERROR;
        }
        (void)uart_set_rx_timeout(port, UART_RX_IDLE_SYMBOLS);
        uart_driver_ready[port] = 1U;
    }

    uart->rx_stop = 0U;
    snprintf(name, sizeof(name), "uart%d_rx", (int)port);
    if (xTaskCreate(UART_RxTask, name, UART_RX_TASK_STACK, uart,
                    UART_RX_TASK_PRIORITY, &uart->rx_task) != pdPASS) {
        uart->rx_task = NULL;
        return BSP_ERROR;
    }
    uart->rx_started = 1U;
    return BSP_OK;
}

void UART_StartReceive(UartInstance_t *uart)
{
    (void)UART_StartReceiveEx(uart);
}

BSP_StatusTypeDef UART_StopReceive(UartInstance_t *uart)
{
    uint32_t waited = 0U;

    if (uart == NULL || uart->registered == 0U || uart->huart == NULL) {
        return BSP_ERROR;
    }
    uart->rx_auto_restart = 0U;
    if (uart->rx_started == 0U) {
        return BSP_OK;
    }

    uart->rx_stop = 1U;
    /* 在接收回调里调用自己：只能置标志，任务会在回调返回后自己退出 */
    if (uart->rx_task == xTaskGetCurrentTaskHandle()) {
        uart->rx_started = 0U;
        return BSP_OK;
    }
    while (uart->rx_task != NULL && waited < UART_RX_STOP_WAIT_MS) {
        vTaskDelay(pdMS_TO_TICKS(UART_RX_POLL_MS));
        waited += UART_RX_POLL_MS;
    }
    if (uart->rx_task != NULL) {
        return BSP_TIMEOUT;
    }
    uart->rx_started = 0U;
    return BSP_OK;
}

/* ---------------------------------------------------------------- 发送 */

BSP_StatusTypeDef UART_TransmitDMAEx(UartInstance_t *uart,
                                     const uint8_t *data,
                                     uint16_t size)
{
    size_t free_size = 0U;
    uart_port_t port;

    if (uart == NULL || uart->registered == 0U || uart->huart == NULL ||
        uart->tx_buffer == NULL || data == NULL || size == 0U ||
        size > UART_TX_BUFFER_SIZE) {
        return BSP_ERROR;
    }
    port = uart->huart->port;
    if (port >= UART_NUM_MAX || uart_driver_ready[port] == 0U) {
        return BSP_ERROR;
    }

    /* 发送环形缓冲放不下就返回 BSP_BUSY，不阻塞调用方 */
    if (uart_get_tx_buffer_free_size(port, &free_size) != ESP_OK ||
        free_size < size) {
        return BSP_BUSY;
    }

    memcpy(uart->tx_buffer, data, size);
    if (uart_write_bytes(port, uart->tx_buffer, size) < 0) {
        UartMonitor_RecordTxError(&uart->monitor);
        return BSP_ERROR;
    }
    uart->monitor.tx_start_tick = BSP_Timer_GetTickMs();
    return BSP_OK;
}

void UART_TransmitDMA(UartInstance_t *uart, const uint8_t *data,
                      uint16_t size)
{
    (void)UART_TransmitDMAEx(uart, data, size);
}

/* ---------------------------------------------------------------- 统计与监控 */

uint16_t UART_GetLastRxSize(const UartInstance_t *uart)
{
    return (uart != NULL) ? UartMonitor_GetLastRxSize(&uart->monitor) : 0U;
}

uint8_t UART_GetLastRxEvent(const UartInstance_t *uart)
{
    return (uart != NULL) ? UartMonitor_GetLastRxEvent(&uart->monitor) : 0U;
}

void UART_ResetStats(UartInstance_t *uart)
{
    if (uart == NULL) {
        return;
    }
    UartMonitor_Reset(&uart->monitor);
}

void UART_MonitorPoll(void)
{
    uint32_t now = BSP_Timer_GetTickMs();

    for (uint8_t i = 0U; i < UART_MAX_INSTANCES; ++i) {
        UartInstance_t *uart = uart_registry[i];

        if (uart == NULL || uart->registered == 0U || uart->huart == NULL) {
            continue;
        }

        /* 接收任务意外退出时按间隔重启 */
        if (uart->rx_auto_restart != 0U && uart->rx_task == NULL &&
            (uint32_t)(now - uart->monitor.last_restart_tick) >=
                UART_MONITOR_RETRY_MS) {
            uart->rx_started = 0U;
            uart->monitor.last_restart_tick = now;
            uart->monitor.rx_restart_attempts++;
            if (UART_StartReceiveEx(uart) != BSP_OK) {
                uart->monitor.rx_restart_failures++;
            }
        }
    }
}
