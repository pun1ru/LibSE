#include "CAN_driver.h"

#include "task.h"

#include <stddef.h>
#include <string.h>

#define CAN_TX_REQUEST_ALL             0xFFFFFFFFU
#define CAN_TX_ERROR_RECOVER_THRESHOLD 128U
#define CAN_TX_FIFO_STUCK_POLLS        3U
#define CAN_RECOVER_COOLDOWN_MS         100U
#define CAN_RECOVER_COOLDOWN_TICKS     pdMS_TO_TICKS(CAN_RECOVER_COOLDOWN_MS)

/* ==================== 临时调试：追 0x146 丢在哪一步 ==================== */
/* 统计每个 ID 的入队、写入硬件 FIFO、接收次数，并记录失败事件。
 * 定位完成后把 CAN_DEBUG_TRACE 改成 0 就能整体关掉。 */
#define CAN_DEBUG_TRACE             0

#if CAN_DEBUG_TRACE
#define CAN_DEBUG_ID_SLOTS          32U   /* 扫描 0x141~0x14A 时 ID 槽会被占满，留够 */
#define CAN_DEBUG_EVENT_SLOTS       32U

typedef struct
{
    uint8_t  used;
    uint16_t id;
    uint8_t  rx_bus;            /* 最后收到该 ID 的 CAN 实例序号 */
    uint32_t enqueue_req;       /* 请求入队次数 */
    uint32_t enqueue_fail;      /* 队列满被丢 */
    uint32_t hw_ok;             /* 写进硬件 FIFO 成功 */
    uint32_t hw_fail;           /* HAL 拒绝 */
    uint32_t rx_count;          /* 中断里收到的帧数 */
    uint32_t last_tx_tick;
    uint32_t last_rx_tick;
} CanDebugIdStat_t;

typedef struct
{
    uint32_t tick;
    uint16_t id;
    uint8_t  kind;              /* 1=入队失败 2=硬件写入失败 3=发送前 FIFO 已满 */
    uint8_t  can_state;         /* 失败时的 hcan->State */
    uint16_t fifo_free;         /* 入队失败时为队列剩余，否则为 FIFO 空闲格数 */
} CanDebugEvent_t;

typedef struct
{
    CanDebugIdStat_t id[CAN_DEBUG_ID_SLOTS];
    CanDebugEvent_t  event[CAN_DEBUG_EVENT_SLOTS];
    uint32_t event_head;
    uint32_t event_count;
    uint32_t min_fifo_free;     /* 每次写硬件前读到的最小空闲格数 */
    uint32_t free_reads;
    uint32_t fifo_full_events;  /* 读到空闲为 0 的次数 */
    uint32_t tx_calls;
    uint32_t enqueue_fail_total;
    uint32_t hw_fail_total;
    uint32_t first_ok_tick;     /* 第一次成功写入硬件的时刻，0 表示还没有过 */
} CanDebug_t;

volatile CanDebug_t canDebug;

static volatile CanDebugIdStat_t *CanDebug_Slot(uint16_t id)
{
    volatile CanDebugIdStat_t *spare = NULL;

    for (uint8_t i = 0U; i < CAN_DEBUG_ID_SLOTS; ++i)
    {
        if (canDebug.id[i].used != 0U)
        {
            if (canDebug.id[i].id == id)
            {
                return &canDebug.id[i];
            }
        }
        else if (spare == NULL)
        {
            spare = &canDebug.id[i];
        }
    }

    if (spare != NULL)
    {
        spare->used = 1U;
        spare->id = id;
    }
    return spare;
}

/* 临时调试：清空逐 ID 统计/查询某 ID 的接收计数，供上层的对照实验用 */
void CanDebug_ResetIds(void)
{
    for (uint8_t i = 0U; i < CAN_DEBUG_ID_SLOTS; ++i)
    {
        canDebug.id[i].used = 0U;
        canDebug.id[i].id = 0U;
        canDebug.id[i].rx_count = 0U;
        canDebug.id[i].last_rx_tick = 0U;
    }
}

uint32_t CanDebug_RxCount(uint16_t id)
{
    for (uint8_t i = 0U; i < CAN_DEBUG_ID_SLOTS; ++i)
    {
        if (canDebug.id[i].used != 0U && canDebug.id[i].id == id)
        {
            return canDebug.id[i].rx_count;
        }
    }
    return 0U;
}

static void CanDebug_Event(uint16_t id, uint8_t kind, uint8_t can_state,
                           uint16_t detail)
{
    volatile CanDebugEvent_t *ev = &canDebug.event[canDebug.event_head];

    ev->tick = xTaskGetTickCount();
    ev->id = id;
    ev->kind = kind;
    ev->can_state = can_state;
    ev->fifo_free = detail;

    canDebug.event_head = (canDebug.event_head + 1U) % CAN_DEBUG_EVENT_SLOTS;
    canDebug.event_count++;
}
#endif

static CanInstance_t *can_registry;
static uint8_t can_registry_count;

/* 临时调试：中断栈(MSP)最低水位 */
volatile uint32_t g_isr_msp_min = 0xFFFFFFFFUL;

BaseType_t CAN_BindRx(CanInstance_t *instance, uint16_t id,
                      CanRxHandler_t handler, void *context)
{
    if (instance == NULL || handler == NULL ||
        instance->rx_binding_count >= CAN_RX_BINDING_MAX) {
        return pdFAIL;
    }

    CanRxBinding_t *binding = &instance->rx_binding[instance->rx_binding_count];
    binding->id = id;
    binding->handler = handler;
    binding->context = context;
    ++instance->rx_binding_count;
    return pdPASS;
}

BaseType_t CAN_BindRxExtended(CanInstance_t *instance, uint32_t id,
                              uint32_t id_mask,
                              CanRxExtendedHandler_t handler, void *context)
{
    if (instance == NULL || handler == NULL || id_mask == 0U ||
        id > CAN_EXTENDED_ID_MAX ||
        instance->rx_ext_binding_count >= CAN_RX_EXT_BINDING_MAX) {
        return pdFAIL;
    }

    CanRxExtendedBinding_t *binding =
        &instance->rx_ext_binding[instance->rx_ext_binding_count];
    binding->id = id;
    binding->id_mask = id_mask;
    binding->handler = handler;
    binding->context = context;
    ++instance->rx_ext_binding_count;
    return pdPASS;
}

void CAN_DispatchRx(const CanInstance_t *instance, uint16_t id,
                    const uint8_t *data, uint8_t length)
{
    for (uint8_t i = 0U; i < instance->rx_binding_count; ++i) {
        const CanRxBinding_t *binding = &instance->rx_binding[i];
        if (binding->id == id) {
            CAN_ISR_STACK_SAMPLE();
            binding->handler(binding->context, id, data, length);
        }
    }
}

void CAN_DispatchRxExtended(const CanInstance_t *instance, uint32_t id,
                            const uint8_t *data, uint8_t length)
{
    if (instance == NULL) {
        return;
    }

    for (uint8_t i = 0U; i < instance->rx_ext_binding_count; ++i) {
        const CanRxExtendedBinding_t *binding = &instance->rx_ext_binding[i];
        if ((id & binding->id_mask) == (binding->id & binding->id_mask)) {
            CAN_ISR_STACK_SAMPLE();
            binding->handler(binding->context, id, data, length);
        }
    }
}

void CAN_RegisterInstances(CanInstance_t *instances, uint8_t count)
{
    can_registry = instances;
    can_registry_count = (instances != NULL) ? count : 0U;
}

CanInstance_t *CAN_GetInstances(uint8_t *count)
{
    if (count != NULL) {
        *count = can_registry_count;
    }
    return can_registry;
}

uint8_t CAN_GetInstanceCount(void)
{
    return can_registry_count;
}

static CanInstance_t *CAN_InstanceFor(BSP_CAN_Handle_t *hcan)
{
    if (hcan == NULL || can_registry == NULL) {
        return NULL;
    }

    for (uint8_t i = 0U; i < can_registry_count; ++i) {
        if (can_registry[i].can == hcan) {
            return &can_registry[i];
        }
    }
    return NULL;
}

static QueueHandle_t CANTransmit_QueueFor(BSP_CAN_Handle_t *hcan)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);
    return (instance != NULL) ? instance->tx_queue : NULL;
}

static HAL_StatusTypeDef CAN_ConfigFilter(const CanInstance_t *instance)
{
    if (instance == NULL || instance->can == NULL)
    {
        return HAL_ERROR;
    }

    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0U;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterID1 = 0U;
    filter.FilterID2 = 0U;
    filter.FilterConfig = (instance->rx_fifo == FDCAN_RX_FIFO0) ?
                          FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1;

    if (HAL_FDCAN_ConfigFilter(instance->can, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }

    FDCAN_FilterTypeDef extended_filter = {0};
    extended_filter.IdType = FDCAN_EXTENDED_ID;
    extended_filter.FilterIndex = 0U;
    extended_filter.FilterType = FDCAN_FILTER_MASK;
    extended_filter.FilterID1 = 0U;
    extended_filter.FilterID2 = 0U;
    extended_filter.FilterConfig = (instance->rx_fifo == FDCAN_RX_FIFO0) ?
                                   FDCAN_FILTER_TO_RXFIFO0 :
                                   FDCAN_FILTER_TO_RXFIFO1;

    if (instance->can->Init.ExtFiltersNbr != 0U &&
        HAL_FDCAN_ConfigFilter(instance->can, &extended_filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_FDCAN_ConfigGlobalFilter(instance->can,
                                        FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_FILTER_REMOTE,
                                        FDCAN_FILTER_REMOTE);
}

void can_filter_init(void)
{
    if (can_registry == NULL) {
        return;
    }

    for (uint8_t i = 0U; i < can_registry_count; ++i) {
        (void)CAN_ConfigFilter(&can_registry[i]);
    }
}

static HAL_StatusTypeDef CAN_ActivateNotifications(CanInstance_t *instance)
{
    if (instance == NULL || instance->can == NULL)
    {
        return HAL_ERROR;
    }

    uint32_t notification = (instance->rx_fifo == FDCAN_RX_FIFO0) ?
                            (FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                             FDCAN_IT_RX_FIFO0_MESSAGE_LOST) :
                            (FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
                             FDCAN_IT_RX_FIFO1_MESSAGE_LOST);
    notification |= FDCAN_IT_ERROR_WARNING |
                    FDCAN_IT_ERROR_PASSIVE |
                    FDCAN_IT_ERROR_LOGGING_OVERFLOW |
                    FDCAN_IT_BUS_OFF;
    return HAL_FDCAN_ActivateNotification(instance->can, notification, 0U);
}

void CANReceiveEnable(BSP_CAN_Handle_t *hcan)
{
    (void)CAN_ActivateNotifications(CAN_InstanceFor(hcan));
}

void CANInitialize(BSP_CAN_Handle_t *hcan)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);
    if (instance == NULL || instance->can == NULL) {
        return;
    }

    CAN_ConfigFilter(instance);
    if (HAL_FDCAN_Start(instance->can) != HAL_OK) {
        instance->monitor.err_reinit++;
        return;
    }
    CANReceiveEnable(instance->can);
}

void BSP_CAN_Start(void)
{
    if (can_registry == NULL) {
        return;
    }

    can_filter_init();
    for (uint8_t i = 0U; i < can_registry_count; ++i) {
        CanInstance_t *instance = &can_registry[i];
        if (instance->can == NULL) {
            continue;
        }
        instance->monitor.tx_fifo_capacity = instance->can->Init.TxFifoQueueElmtsNbr;
        instance->monitor.tx_fifo_min_free = instance->monitor.tx_fifo_capacity;
        if (HAL_FDCAN_Start(instance->can) != HAL_OK) {
            instance->monitor.err_reinit++;
            continue;
        }
        CANReceiveEnable(instance->can);
    }
}

static void CAN_MonitorRefresh(CanInstance_t *instance)
{
    BSP_CAN_Handle_t *hcan = instance->can;
    CANTxMonitor *monitor = &instance->monitor;
    FDCAN_ProtocolStatusTypeDef protocol_status;
    FDCAN_ErrorCountersTypeDef error_counters;

    monitor->tx_fifo_capacity = hcan->Init.TxFifoQueueElmtsNbr;
    monitor->tx_fifo_free = HAL_FDCAN_GetTxFifoFreeLevel(hcan);
    monitor->tx_fifo_used = monitor->tx_fifo_capacity > monitor->tx_fifo_free ?
                            monitor->tx_fifo_capacity - monitor->tx_fifo_free : 0U;
    if (monitor->tx_fifo_free < monitor->tx_fifo_min_free)
    {
        monitor->tx_fifo_min_free = monitor->tx_fifo_free;
    }
    if (monitor->tx_fifo_capacity != 0U && monitor->tx_fifo_free == 0U)
    {
        monitor->tx_fifo_full_count++;
    }
    else
    {
        monitor->tx_fifo_full_count = 0U;
    }

    monitor->rx_fifo0_capacity = hcan->Init.RxFifo0ElmtsNbr;
    if (monitor->rx_fifo0_capacity != 0U)
    {
        monitor->rx_fifo0_fill = HAL_FDCAN_GetRxFifoFillLevel(hcan, FDCAN_RX_FIFO0);
        monitor->rx_fifo0_free = monitor->rx_fifo0_capacity - monitor->rx_fifo0_fill;
        if (monitor->rx_fifo0_fill > monitor->rx_fifo0_peak_fill)
        {
            monitor->rx_fifo0_peak_fill = monitor->rx_fifo0_fill;
        }
    }
    monitor->rx_fifo1_capacity = hcan->Init.RxFifo1ElmtsNbr;
    if (monitor->rx_fifo1_capacity != 0U)
    {
        monitor->rx_fifo1_fill = HAL_FDCAN_GetRxFifoFillLevel(hcan, FDCAN_RX_FIFO1);
        monitor->rx_fifo1_free = monitor->rx_fifo1_capacity - monitor->rx_fifo1_fill;
        if (monitor->rx_fifo1_fill > monitor->rx_fifo1_peak_fill)
        {
            monitor->rx_fifo1_peak_fill = monitor->rx_fifo1_fill;
        }
    }

    if (HAL_FDCAN_GetProtocolStatus(hcan, &protocol_status) == HAL_OK)
    {
        monitor->last_error_code = protocol_status.LastErrorCode;
        monitor->data_last_error_code = protocol_status.DataLastErrorCode;
        monitor->activity = protocol_status.Activity;
        monitor->error_passive = protocol_status.ErrorPassive;
        monitor->warning = protocol_status.Warning;
        monitor->bus_off = protocol_status.BusOff;
    }
    if (HAL_FDCAN_GetErrorCounters(hcan, &error_counters) == HAL_OK)
    {
        monitor->tx_error_cnt = error_counters.TxErrorCnt;
        monitor->rx_error_cnt = error_counters.RxErrorCnt;
        monitor->rx_error_passive = error_counters.RxErrorPassive;
    }
    monitor->hal_error_code = hcan->ErrorCode;
}

static HAL_StatusTypeDef CAN_Recover(CanInstance_t *instance)
{
    BSP_CAN_Handle_t *hcan = instance->can;

    /* Recovery re-runs HAL_FDCAN_Init(); keep automatic retransmission on,
     * otherwise CCCR.DAR is restored and LK feedback frames with smaller IDs
     * can silently starve commands on the same bus. */
    hcan->Init.AutoRetransmission = ENABLE;

    if (hcan->State == HAL_FDCAN_STATE_BUSY)
    {
        (void)HAL_FDCAN_AbortTxRequest(hcan, CAN_TX_REQUEST_ALL);
        (void)HAL_FDCAN_Stop(hcan);
    }
    if (HAL_FDCAN_DeInit(hcan) != HAL_OK ||
        HAL_FDCAN_Init(hcan) != HAL_OK ||
        /* HAL init overwrites DBTP. Restore the BRS sample point before Start. */
        (hcan->Init.FrameFormat == FDCAN_FRAME_FD_BRS &&
         (HAL_FDCAN_ConfigTxDelayCompensation(hcan,
              hcan->Init.DataPrescaler * (1U + hcan->Init.DataTimeSeg1), 0U) != HAL_OK ||
          HAL_FDCAN_EnableTxDelayCompensation(hcan) != HAL_OK)) ||
        CAN_ConfigFilter(instance) != HAL_OK ||
        HAL_FDCAN_Start(hcan) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return CAN_ActivateNotifications(instance);
}

void CAN_MonitorPoll(void)
{
    if (can_registry == NULL)
    {
        return;
    }

    for (uint8_t index = 0U; index < can_registry_count; ++index)
    {
        CanInstance_t *instance = &can_registry[index];
        CANTxMonitor *monitor = &instance->monitor;
        TickType_t now;
        uint8_t fifo_stuck;

        if (instance->can == NULL || instance->tx_mutex == NULL ||
            xSemaphoreTake(instance->tx_mutex, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        CAN_MonitorRefresh(instance);
        fifo_stuck = monitor->tx_fifo_full_count >= CAN_TX_FIFO_STUCK_POLLS &&
                     (monitor->error_passive != 0U || monitor->warning != 0U ||
                      monitor->tx_error_cnt >= CAN_TX_ERROR_RECOVER_THRESHOLD);
        if (monitor->bus_off != 0U || fifo_stuck != 0U ||
            instance->can->State != HAL_FDCAN_STATE_BUSY)
        {
            now = xTaskGetTickCount();
            if (monitor->last_recover_tick == 0U ||
                (TickType_t)(now - monitor->last_recover_tick) >= CAN_RECOVER_COOLDOWN_TICKS)
            {
                monitor->last_recover_tick = now;
                monitor->tx_fifo_full_count = 0U;
                monitor->last_recover_reason = monitor->bus_off != 0U ?
                                               CAN_RECOVER_REASON_BUS_OFF :
                                               (fifo_stuck != 0U ?
                                                CAN_RECOVER_REASON_TX_STUCK :
                                                CAN_RECOVER_REASON_NOT_RUNNING);
                monitor->last_recover_error_code = monitor->last_error_code;
                monitor->last_recover_hal_error_code = monitor->hal_error_code;
                monitor->last_recover_tx_error_cnt = monitor->tx_error_cnt;
                monitor->err_reinit++;
                if (CAN_Recover(instance) == HAL_OK)
                {
                    monitor->recover_success++;
                }
                else
                {
                    monitor->recover_fail++;
                }
                CAN_MonitorRefresh(instance);
            }
        }
        xSemaphoreGive(instance->tx_mutex);
    }
}

uint8_t BSP_CAN_SendStandard(BSP_CAN_Handle_t *hfdcan, uint16_t id,
                         const uint8_t *data, uint32_t len)
{
    CanInstance_t *instance = CAN_InstanceFor(hfdcan);
    HAL_StatusTypeDef send_status;
#if CAN_DEBUG_TRACE
    volatile CanDebugIdStat_t *dbg = CanDebug_Slot(id);
    uint16_t fifo_free = 0xFFFFU;
    uint8_t can_state = 0U;

    if (hfdcan != NULL)
    {
        can_state = (uint8_t)hfdcan->State;
        fifo_free = (uint16_t)HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);
        canDebug.tx_calls++;
        if (canDebug.free_reads == 0U || fifo_free < canDebug.min_fifo_free)
        {
            canDebug.min_fifo_free = fifo_free;
        }
        canDebug.free_reads++;
        if (fifo_free == 0U)
        {
            canDebug.fifo_full_events++;
            CanDebug_Event(id, 3U, can_state, fifo_free);
        }
        if (dbg != NULL)
        {
            dbg->last_tx_tick = xTaskGetTickCount();
        }
    }
#endif
    if (instance != NULL && (id > CAN_STANDARD_ID_MAX || len > CAN_FRAME_DATA_MAX ||
                             (len != 0U && data == NULL))) {
        instance->monitor.tx_fail++;
        instance->monitor.last_fail_id = id;
        return 1U;
    }
    if (hfdcan == NULL || id > CAN_STANDARD_ID_MAX || len > CAN_FRAME_DATA_MAX ||
        (len != 0U && data == NULL)) {
        return 1U;
    }

    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    /* The HAL expects the DLC code (0..8), not a value shifted into a register. */
    header.DataLength = len;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    if (instance != NULL && instance->tx_mutex != NULL)
    {
        if (xSemaphoreTake(instance->tx_mutex, portMAX_DELAY) != pdTRUE)
        {
            instance->monitor.tx_fail++;
            instance->monitor.last_fail_id = id;
            return 1U;
        }
    }
    send_status = HAL_FDCAN_AddMessageToTxFifoQ(
        hfdcan, &header, (uint8_t *)(uintptr_t)data);
    if (instance != NULL && instance->tx_mutex != NULL)
    {
        xSemaphoreGive(instance->tx_mutex);
    }
    if (send_status != HAL_OK) {
        if (instance != NULL) {
            instance->monitor.tx_fail++;
            instance->monitor.last_fail_id = id;
        }
#if CAN_DEBUG_TRACE
        canDebug.hw_fail_total++;
        if (dbg != NULL) {
            dbg->hw_fail++;
        }
        CanDebug_Event(id, 2U, can_state, fifo_free);
#endif
        return 1U;
    }
    if (instance != NULL) {
        instance->monitor.tx_ok++;
    }
#if CAN_DEBUG_TRACE
    if (dbg != NULL) {
        dbg->hw_ok++;
        if (canDebug.first_ok_tick == 0U) {
            canDebug.first_ok_tick = xTaskGetTickCount();
        }
    }
#endif
    return 0U;
}

static uint32_t CAN_LengthToDLC(uint32_t len)
{
    switch (len) {
    case 12U: return FDCAN_DLC_BYTES_12;
    case 16U: return FDCAN_DLC_BYTES_16;
    case 20U: return FDCAN_DLC_BYTES_20;
    case 24U: return FDCAN_DLC_BYTES_24;
    case 32U: return FDCAN_DLC_BYTES_32;
    case 48U: return FDCAN_DLC_BYTES_48;
    case CAN_FD_DATA_MAX: return FDCAN_DLC_BYTES_64;
    default: return len <= CAN_FRAME_DATA_MAX ? len : UINT32_MAX;
    }
}

/* H7 TxElmtSize counts 32-bit words, including two header words. */
static uint8_t CAN_FDReady(const BSP_CAN_Handle_t *hcan, uint32_t len, uint8_t brs)
{
    if (hcan == NULL || brs > 1U || CAN_LengthToDLC(len) == UINT32_MAX) {
        return 0U;
    }
    const uint32_t mode = hcan->Init.FrameFormat;
    return (mode == FDCAN_FRAME_FD_BRS || (mode == FDCAN_FRAME_FD_NO_BRS && brs == 0U)) &&
           hcan->Init.TxElmtSize >= 2U + (len + 3U) / 4U;
}

static uint8_t CAN_SendData(BSP_CAN_Handle_t *hfdcan, uint32_t id, uint32_t id_type,
                            const uint8_t *data, uint32_t len, uint32_t format, uint8_t brs)
{
    if (hfdcan == NULL) {
        return 1U;
    }
    CanInstance_t *instance = CAN_InstanceFor(hfdcan);
    HAL_StatusTypeDef send_status;
    const uint32_t dlc = CAN_LengthToDLC(len);
    const uint32_t max_id = id_type == FDCAN_STANDARD_ID ? CAN_STANDARD_ID_MAX : CAN_EXTENDED_ID_MAX;
    if (id > max_id || (len != 0U && data == NULL) ||
        (format == FDCAN_CLASSIC_CAN && len > CAN_FRAME_DATA_MAX) ||
        (format == FDCAN_FD_CAN && (id_type != FDCAN_STANDARD_ID || !CAN_FDReady(hfdcan, len, brs)))) {
        if (instance != NULL) {
            instance->monitor.tx_fail++;
            instance->monitor.last_fail_id = (uint16_t)id;
        }
        return 1U;
    }

    /* The HAL reads whole words even for a partial final word. */
    uint8_t partial[CAN_FRAME_DATA_MAX] = {0};
    uint8_t *payload = (uint8_t *)(uintptr_t)data;
    if ((len & 3U) != 0U || len == 0U) {
        if (len != 0U) {
            memcpy(partial, data, len);
        }
        payload = partial;
    }
    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = id;
    header.IdType = id_type;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = brs != 0U ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    header.FDFormat = format;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    if (instance != NULL && instance->tx_mutex != NULL)
    {
        if (xSemaphoreTake(instance->tx_mutex, portMAX_DELAY) != pdTRUE)
        {
            instance->monitor.tx_fail++;
            instance->monitor.last_fail_id = (uint16_t)id;
            return 1U;
        }
    }
    send_status = HAL_FDCAN_AddMessageToTxFifoQ(
        hfdcan, &header, payload);
    if (instance != NULL && instance->tx_mutex != NULL)
    {
        xSemaphoreGive(instance->tx_mutex);
    }
    if (send_status != HAL_OK) {
        if (instance != NULL) {
            instance->monitor.tx_fail++;
            instance->monitor.last_fail_id = (uint16_t)id;
        }
        return 1U;
    }
    if (instance != NULL) {
        instance->monitor.tx_ok++;
    }
    return 0U;
}

uint8_t BSP_CAN_SendExtended(BSP_CAN_Handle_t *hfdcan, uint32_t id,
                             const uint8_t *data, uint32_t len)
{
    return CAN_SendData(hfdcan, id, FDCAN_EXTENDED_ID, data, len, FDCAN_CLASSIC_CAN, 0U);
}

uint8_t BSP_CAN_SendFDStandard(BSP_CAN_Handle_t *hfdcan, uint16_t id,
                               const uint8_t *data, uint32_t len, uint8_t brs)
{
    return CAN_SendData(hfdcan, id, FDCAN_STANDARD_ID, data, len, FDCAN_FD_CAN, brs);
}

uint8_t BSP_CAN_SendFrame(const CanTxFrame_t *frame)
{
    if (frame == NULL || frame->can == NULL || frame->extended > 1U || frame->fd > 1U ||
        (frame->fd && frame->extended) || (!frame->fd && frame->brs) ||
        (!frame->extended && frame->id > CAN_STANDARD_ID_MAX)) {
        return 1U;
    }
    if (frame->fd) {
        return BSP_CAN_SendFDStandard(frame->can, (uint16_t)frame->id, frame->data,
                                      frame->length, frame->brs);
    }
    if (frame->extended) {
        return BSP_CAN_SendExtended(frame->can, frame->id, frame->data, frame->length);
    }
    return BSP_CAN_SendStandard(frame->can, (uint16_t)frame->id, frame->data, frame->length);
}

BaseType_t CANTransmit_EnqueueFD(BSP_CAN_Handle_t *hcan, uint16_t std_id,
                                const uint8_t *data, uint32_t len, uint8_t brs)
{
    if (std_id > CAN_STANDARD_ID_MAX || (len != 0U && data == NULL) ||
        !CAN_FDReady(hcan, len, brs)) {
        return pdFAIL;
    }
    QueueHandle_t queue = CANTransmit_QueueFor(hcan);
    if (queue == NULL) {
        return pdFAIL;
    }
    CanTxFrame_t frame = {.can = hcan, .id = std_id, .fd = 1U, .brs = brs, .length = (uint8_t)len};
    if (len != 0U) {
        memcpy(frame.data, data, len);
    }
    return xQueueSend(queue, &frame, 0U);
}

BaseType_t CANTransmit_QueueInit(void)
{
    if (can_registry == NULL || can_registry_count == 0U) {
        return pdFAIL;
    }

    for (uint8_t i = 0U; i < can_registry_count; ++i) {
        if (can_registry[i].tx_mutex == NULL)
        {
            can_registry[i].tx_mutex = xSemaphoreCreateMutex();
        }
        if (can_registry[i].tx_queue == NULL) {
            can_registry[i].tx_queue = xQueueCreate(CAN_TX_QUEUE_LENGTH,
                                                     sizeof(CanTxFrame_t));
        }
        if (can_registry[i].tx_mutex == NULL ||
            can_registry[i].tx_queue == NULL)
        {
            return pdFAIL;
        }
    }
    return pdPASS;
}

#if defined(FDCAN3)
/* Temporary CAN3 trace: publish sequence last. No printing or float math in ISR. */
typedef struct {
    uint32_t seq, id, dlc, extended, remote, fd;
    uint8_t data[8];  /* First eight bytes; zero padded. */
    uint8_t dm_candidate, motor_id, status, mos_temp, rotor_temp;
    uint16_t pos_raw, vel_raw, torque_raw;
} Can3TraceFrame;
volatile struct {
    uint32_t count, id18_count, stir_count, latest;
    Can3TraceFrame frames[16];
} can3Trace;

static void TraceCan3(const FDCAN_RxHeaderTypeDef *h, const uint8_t *d)
{
    const uint32_t n = can3Trace.count;
    Can3TraceFrame f = {0};
    f.id = h->Identifier;
    f.dlc = h->DataLength;
    f.extended = h->IdType == FDCAN_EXTENDED_ID;
    f.remote = h->RxFrameType != FDCAN_DATA_FRAME;
    f.fd = h->FDFormat != FDCAN_CLASSIC_CAN;
    if (!f.remote) {
        for (unsigned i = 0; i < 8 && i < f.dlc; ++i) f.data[i] = d[i];
    }
    if (!f.extended && f.id == 0x18U) ++can3Trace.id18_count;
    if (!f.extended && !f.remote && !f.fd && f.dlc == 8U) {
        f.dm_candidate = 1;
        f.motor_id = d[0] & 15U;
        f.status = d[0] >> 4;
        f.pos_raw = (d[1] << 8) | d[2];
        f.vel_raw = (d[3] << 4) | (d[4] >> 4);
        f.torque_raw = ((d[4] & 15U) << 8) | d[5];
        f.mos_temp = d[6];
        f.rotor_temp = d[7];
        if (f.id == 0x18U && f.motor_id == 8U) ++can3Trace.stir_count;
    }
    can3Trace.frames[n & 15U] = f;
    can3Trace.frames[n & 15U].seq = n + 1U;
    can3Trace.latest = n & 15U;
    can3Trace.count = n + 1U;
}
#endif

/* 在中断里读空硬件 FIFO，每帧直接分发给绑定的回调，不经队列和任务
 * 即使实例没登记也要读空，否则 FIFO 满了会一直触发中断 */
static void CANReceive_FromIsr(BSP_CAN_Handle_t *hcan, uint32_t fifo)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);
    FDCAN_RxHeaderTypeDef header;
    uint8_t rx_data[64];

    CAN_ISR_STACK_SAMPLE();

    if (hcan == NULL) {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(hcan, fifo) != 0U) {
        if (HAL_FDCAN_GetRxMessage(hcan, fifo, &header, rx_data) != HAL_OK) {
            break;
        }

#if defined(FDCAN3)
        if (hcan->Instance == FDCAN3) TraceCan3(&header, rx_data);
#endif
        if (instance == NULL || header.RxFrameType != FDCAN_DATA_FRAME ||
            header.DataLength > FDCAN_DLC_BYTES_64) {
            continue;
        }
        /* H7 HAL returns the DLC code, not the payload length. */
        static const uint8_t bytes[16] = {
            0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
        };
        const uint8_t length = bytes[header.DataLength];
        if (header.FDFormat == FDCAN_CLASSIC_CAN) {
            if (length > CAN_FRAME_DATA_MAX) continue;
        } else {
            const uint32_t size = fifo == FDCAN_RX_FIFO1 ? hcan->Init.RxFifo1ElmtSize
                                                         : hcan->Init.RxFifo0ElmtSize;
            if (hcan->Init.FrameFormat == FDCAN_FRAME_CLASSIC ||
                size < 2U + (length + 3U) / 4U) continue;
        }

        if (header.IdType == FDCAN_STANDARD_ID) {
            CAN_DispatchRx(instance, (uint16_t)header.Identifier, rx_data,
                           length);
        } else if (header.IdType == FDCAN_EXTENDED_ID) {
            CAN_DispatchRxExtended(instance, header.Identifier, rx_data,
                                   length);
        }
#if CAN_DEBUG_TRACE
        {
            volatile CanDebugIdStat_t *dbg =
                CanDebug_Slot((uint16_t)header.Identifier);

            if (dbg != NULL)
            {
                dbg->rx_count++;
                dbg->rx_bus = (uint8_t)(instance - can_registry);
                dbg->last_rx_tick = xTaskGetTickCountFromISR();
            }
        }
#endif
    }
}

void HAL_FDCAN_RxFifo0Callback(BSP_CAN_Handle_t *hcan, uint32_t flags)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);

    if (instance != NULL &&
        (flags & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) {
        instance->monitor.rx_fifo0_lost++;
    }
    if ((flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U) {
        CANReceive_FromIsr(hcan, FDCAN_RX_FIFO0);
    }
}

void HAL_FDCAN_RxFifo1Callback(BSP_CAN_Handle_t *hcan, uint32_t flags)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);

    if (instance != NULL &&
        (flags & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0U) {
        instance->monitor.rx_fifo1_lost++;
    }
    if ((flags & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0U) {
        CANReceive_FromIsr(hcan, FDCAN_RX_FIFO1);
    }
}

void HAL_FDCAN_ErrorCallback(BSP_CAN_Handle_t *hcan)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);
    if (instance != NULL) {
        instance->monitor.err_callback++;
        instance->monitor.hal_error_code = hcan->ErrorCode;
    }
}

void HAL_FDCAN_ErrorStatusCallback(BSP_CAN_Handle_t *hcan, uint32_t flags)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);
    if (instance != NULL)
    {
        instance->monitor.err_status_callback++;
        if ((flags & FDCAN_IT_ERROR_WARNING) != 0U)
        {
            instance->monitor.error_warning_callback++;
            instance->monitor.warning = 1U;
        }
        if ((flags & FDCAN_IT_ERROR_PASSIVE) != 0U)
        {
            instance->monitor.error_passive_callback++;
            instance->monitor.error_passive = 1U;
        }
        if ((flags & FDCAN_IT_ERROR_LOGGING_OVERFLOW) != 0U)
        {
            instance->monitor.error_log_overflow_callback++;
        }
        if ((flags & FDCAN_IT_BUS_OFF) != 0U)
        {
            instance->monitor.error_passive = 1U;
            instance->monitor.bus_off = 1U;
        }
    }
}

BaseType_t CANTransmit_EnqueueLength(BSP_CAN_Handle_t *hcan,
                                     uint16_t std_id, const uint8_t *data,
                                     uint8_t len)
{
    QueueHandle_t queue = CANTransmit_QueueFor(hcan);
    BaseType_t sent;
#if CAN_DEBUG_TRACE
    volatile CanDebugIdStat_t *dbg = CanDebug_Slot(std_id);
#endif

    if (queue == NULL || std_id > CAN_STANDARD_ID_MAX ||
        len > CAN_FRAME_DATA_MAX || (len != 0U && data == NULL)) {
        return pdFAIL;
    }

    CanTxFrame_t frame = {0};
    frame.can = hcan;
    frame.id = std_id;
    frame.extended = 0U;
    frame.length = len;
    if (len != 0U) {
        memcpy(frame.data, data, len);
    }
    sent = xQueueSend(queue, &frame, 0U);
#if CAN_DEBUG_TRACE
    if (dbg != NULL)
    {
        dbg->enqueue_req++;
        if (sent != pdPASS)
        {
            /* 队列满时这里原本是静默丢弃，现在记账 */
            dbg->enqueue_fail++;
            canDebug.enqueue_fail_total++;
            CanDebug_Event(std_id, 1U, 0U,
                           (uint16_t)uxQueueMessagesWaiting(queue));
        }
    }
#endif
    return sent;
}

BaseType_t CANTransmit_EnqueueExtendedLength(BSP_CAN_Handle_t *hcan,
                                             uint32_t ext_id,
                                             const uint8_t *data,
                                             uint8_t len)
{
    QueueHandle_t queue = CANTransmit_QueueFor(hcan);

    if (queue == NULL || ext_id > CAN_EXTENDED_ID_MAX ||
        len > CAN_FRAME_DATA_MAX || (len != 0U && data == NULL)) {
        return pdFAIL;
    }

    CanTxFrame_t frame = {0};
    frame.can = hcan;
    frame.id = ext_id;
    frame.extended = 1U;
    frame.length = len;
    if (len != 0U) {
        memcpy(frame.data, data, len);
    }
    return xQueueSend(queue, &frame, 0U);
}

BaseType_t CANTransmit_EnqueueExtended(
    BSP_CAN_Handle_t *hcan, uint32_t ext_id,
    const uint8_t data[CAN_FRAME_DATA_MAX])
{
    return CANTransmit_EnqueueExtendedLength(hcan, ext_id, data,
                                             CAN_FRAME_DATA_MAX);
}

BaseType_t CANTransmit_Enqueue(BSP_CAN_Handle_t *hcan, uint16_t std_id,
                               const uint8_t data[CAN_FRAME_DATA_MAX])
{
#if defined(FDCAN3)
    if (hcan != NULL && hcan->Instance == FDCAN3 && hcan->Init.FrameFormat == FDCAN_FRAME_FD_BRS) {
        return CANTransmit_EnqueueFD(hcan, std_id, data, 8U, 1U);
    }
#endif
    return CANTransmit_EnqueueLength(hcan, std_id, data,
                                     CAN_FRAME_DATA_MAX);
}

void CANTransmit_U8(BSP_CAN_Handle_t *hcan, uint32_t std_id,
                    uint8_t data[])
{
    (void)BSP_CAN_SendStandard(hcan, (uint16_t)std_id, data,
                           CAN_FRAME_DATA_MAX);
}

void CANTransmit_I16(BSP_CAN_Handle_t *hcan, uint32_t std_id,
                     int16_t output1, int16_t output2, int16_t output3,
                     int16_t output4)
{
    int16_t values[4] = {output1, output2, output3, output4};
    uint8_t data[CAN_FRAME_DATA_MAX];
    for (uint8_t i = 0U; i < 4U; ++i) {
        data[2U * i] = (uint8_t)((uint16_t)values[i] >> 8U);
        data[2U * i + 1U] = (uint8_t)values[i];
    }
    (void)BSP_CAN_SendStandard(hcan, (uint16_t)std_id, data,
                           CAN_FRAME_DATA_MAX);
}
