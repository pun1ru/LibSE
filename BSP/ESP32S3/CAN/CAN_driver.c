#include "CAN_driver.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "bsp_can";

static CanInstance_t *can_registry;
static uint8_t can_registry_count;

/* ---------------------------------------------------------------- 绑定与分发 */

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
    if (instance == NULL) {
        return;
    }
    for (uint8_t i = 0U; i < instance->rx_binding_count; ++i) {
        const CanRxBinding_t *binding = &instance->rx_binding[i];
        if (binding->id == id) {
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

/* ---------------------------------------------------------------- TWAI 回调（中断里执行） */

static bool CAN_OnRxDone(twai_node_handle_t handle,
                         const twai_rx_done_event_data_t *edata, void *user_ctx)
{
    CanInstance_t *instance = (CanInstance_t *)user_ctx;
    uint8_t rx_data[CAN_FRAME_DATA_MAX];
    twai_frame_t frame = {
        .buffer = rx_data,
        .buffer_len = sizeof(rx_data),
    };

    (void)edata;
    if (instance == NULL) {
        return false;
    }
    if (twai_node_receive_from_isr(handle, &frame) != ESP_OK) {
        return false;
    }
    if (frame.header.rtr || frame.header.fdf ||
        frame.header.dlc > CAN_FRAME_DATA_MAX) {
        return false;
    }

    /* classic CAN 的 dlc 0~8 就等于字节数 */
    if (frame.header.ide) {
        CAN_DispatchRxExtended(instance, frame.header.id, rx_data,
                               (uint8_t)frame.header.dlc);
    } else {
        CAN_DispatchRx(instance, (uint16_t)frame.header.id, rx_data,
                       (uint8_t)frame.header.dlc);
    }
    return false;
}

static bool CAN_OnTxDone(twai_node_handle_t handle,
                         const twai_tx_done_event_data_t *edata, void *user_ctx)
{
    CanInstance_t *instance = (CanInstance_t *)user_ctx;

    (void)handle;
    if (instance != NULL) {
        CanTxSlot_t *slot = (CanTxSlot_t *)edata->done_tx_frame;
        __atomic_store_n(&slot->busy, 0U, __ATOMIC_RELEASE);
        if (edata->is_tx_success) {
            instance->monitor.tx_ok++;
        } else {
            instance->monitor.tx_fail++;
        }
    }
    return false;
}

static bool CAN_OnError(twai_node_handle_t handle,
                        const twai_error_event_data_t *edata, void *user_ctx)
{
    CanInstance_t *instance = (CanInstance_t *)user_ctx;

    (void)handle;
    if (instance != NULL) {
        instance->monitor.err_callback++;
        instance->monitor.last_error_code = edata->err_flags.val;
    }
    return false;
}

static bool CAN_OnStateChange(twai_node_handle_t handle,
                              const twai_state_change_event_data_t *edata,
                              void *user_ctx)
{
    CanInstance_t *instance = (CanInstance_t *)user_ctx;

    (void)handle;
    if (instance == NULL) {
        return false;
    }
    instance->monitor.err_status_callback++;
    instance->monitor.warning = (edata->new_sta == TWAI_ERROR_WARNING);
    instance->monitor.error_passive = (edata->new_sta == TWAI_ERROR_PASSIVE ||
                                       edata->new_sta == TWAI_ERROR_BUS_OFF);
    instance->monitor.bus_off = (edata->new_sta == TWAI_ERROR_BUS_OFF);
    if (edata->new_sta == TWAI_ERROR_WARNING) {
        instance->monitor.error_warning_callback++;
    } else if (edata->new_sta == TWAI_ERROR_PASSIVE) {
        instance->monitor.error_passive_callback++;
    }
    return false;
}

/* ---------------------------------------------------------------- 初始化 */

static esp_err_t CAN_StartNode(CanInstance_t *instance)
{
    BSP_CAN_Handle_t *h = instance->can;
    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = h->tx_pin,
            .rx = h->rx_pin,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing = {
            .bitrate = (h->bitrate != 0U) ? h->bitrate : CAN_DEFAULT_BITRATE,
        },
        .fail_retry_cnt = 3,
        .tx_queue_depth = CAN_TX_QUEUE_LENGTH,
        .intr_priority = 0,
    };
    twai_event_callbacks_t cbs = {
        .on_rx_done = CAN_OnRxDone,
        .on_tx_done = CAN_OnTxDone,
        .on_error = CAN_OnError,
        .on_state_change = CAN_OnStateChange,
    };

    if (h->node == NULL) {
        ESP_RETURN_ON_ERROR(twai_new_node_onchip(&cfg, &h->node), TAG,
                            "new node failed");
        ESP_RETURN_ON_ERROR(
            twai_node_register_event_callbacks(h->node, &cbs, instance), TAG,
            "register callbacks failed");
    }
    ESP_RETURN_ON_ERROR(twai_node_enable(h->node), TAG, "enable failed");
    h->started = 1U;
    instance->monitor.tx_fifo_capacity = CAN_TX_QUEUE_LENGTH;
    return ESP_OK;
}

/* ESP32-S3 的 TWAI 默认接收所有帧，按 ID 的过滤由 CAN_Dispatch* 完成，
 * 这里只为与 H7 的初始化流程保持一致。 */
void can_filter_init(void)
{
}

void CANReceiveEnable(BSP_CAN_Handle_t *hcan)
{
    CanInstance_t *instance = CAN_InstanceFor(hcan);

    if (instance != NULL && hcan->started == 0U) {
        (void)CAN_StartNode(instance);
    }
}

void CANInitialize(BSP_CAN_Handle_t *hcan)
{
    CANReceiveEnable(hcan);
}

void BSP_CAN_Start(void)
{
    for (uint8_t i = 0U; i < can_registry_count; ++i) {
        if (can_registry[i].can == NULL) {
            continue;
        }
        if (CAN_StartNode(&can_registry[i]) != ESP_OK) {
            ESP_LOGE(TAG, "CAN instance %u start failed", (unsigned)i);
        }
    }
}

BaseType_t CANTransmit_QueueInit(void)
{
    if (can_registry == NULL || can_registry_count == 0U) {
        return pdFAIL;
    }

    for (uint8_t i = 0U; i < can_registry_count; ++i) {
        if (can_registry[i].tx_mutex == NULL) {
            can_registry[i].tx_mutex = xSemaphoreCreateMutex();
        }
        if (can_registry[i].tx_queue == NULL) {
            can_registry[i].tx_queue =
                xQueueCreate(CAN_TX_QUEUE_LENGTH, sizeof(CanTxFrame_t));
        }
        if (can_registry[i].tx_mutex == NULL ||
            can_registry[i].tx_queue == NULL) {
            return pdFAIL;
        }
    }
    return pdPASS;
}

/* ---------------------------------------------------------------- 监控与恢复 */

static void CAN_MonitorRefresh(CanInstance_t *instance)
{
    twai_node_status_t status;
    twai_node_record_t record;

    if (instance->can == NULL || instance->can->node == NULL ||
        twai_node_get_info(instance->can->node, &status, &record) != ESP_OK) {
        return;
    }
    instance->monitor.tx_error_cnt = status.tx_error_count;
    instance->monitor.rx_error_cnt = status.rx_error_count;
    instance->monitor.tx_fifo_free = status.tx_queue_remaining;
    instance->monitor.tx_fifo_used =
        (instance->monitor.tx_fifo_capacity > status.tx_queue_remaining)
            ? instance->monitor.tx_fifo_capacity - status.tx_queue_remaining
            : 0U;
    if (instance->monitor.tx_fifo_min_free == 0U ||
        status.tx_queue_remaining < instance->monitor.tx_fifo_min_free) {
        instance->monitor.tx_fifo_min_free = status.tx_queue_remaining;
    }
    if (status.tx_queue_remaining == 0U) {
        instance->monitor.tx_fifo_full_count++;
    }
    instance->monitor.bus_off = (status.state == TWAI_ERROR_BUS_OFF);
    instance->monitor.error_passive = (status.state == TWAI_ERROR_PASSIVE);
    instance->monitor.warning = (status.state == TWAI_ERROR_WARNING);
}

static esp_err_t CAN_Recover(CanInstance_t *instance, uint32_t reason)
{
    esp_err_t err;

    instance->monitor.last_recover_reason = reason;
    instance->monitor.last_recover_error_code = instance->monitor.last_error_code;
    instance->monitor.last_recover_tx_error_cnt = instance->monitor.tx_error_cnt;
    instance->monitor.last_recover_tick = xTaskGetTickCount();

    /* bus-off 时由硬件按 128 次 11 位隐性电平序列恢复，recover 只是发起 */
    err = twai_node_recover(instance->can->node);
    if (err == ESP_OK) {
        instance->monitor.recover_success++;
    } else {
        instance->monitor.recover_fail++;
        instance->monitor.last_recover_hal_error_code = (uint32_t)err;
    }
    return err;
}

void CAN_MonitorPoll(void)
{
    for (uint8_t i = 0U; i < can_registry_count; ++i) {
        CanInstance_t *instance = &can_registry[i];

        if (instance->can == NULL || instance->can->node == NULL ||
            instance->can->started == 0U) {
            continue;
        }
        CAN_MonitorRefresh(instance);
        if (instance->monitor.bus_off != 0U) {
            (void)CAN_Recover(instance, CAN_RECOVER_REASON_BUS_OFF);
        }
    }
}

/* ---------------------------------------------------------------- 发送 */

static uint8_t CAN_SendFrame(BSP_CAN_Handle_t *hfdcan, uint32_t id,
                             uint8_t extended, const uint8_t *data,
                             uint32_t len)
{
    CanInstance_t *instance = CAN_InstanceFor(hfdcan);
    uint32_t id_max = extended ? CAN_EXTENDED_ID_MAX : CAN_STANDARD_ID_MAX;
    CanTxSlot_t *slot = NULL;
    esp_err_t err;

    if (instance == NULL || instance->monitor.bus_off || hfdcan == NULL ||
        hfdcan->node == NULL || hfdcan->started == 0U ||
        id > id_max || len > CAN_FRAME_DATA_MAX ||
        (len != 0U && data == NULL)) {
        if (instance != NULL) {
            instance->monitor.tx_fail++;
            instance->monitor.last_fail_id = (uint16_t)id;
        }
        return 1U;
    }

    if (instance != NULL && instance->tx_mutex != NULL &&
        xSemaphoreTake(instance->tx_mutex, portMAX_DELAY) != pdTRUE) {
        instance->monitor.tx_fail++;
        instance->monitor.last_fail_id = (uint16_t)id;
        return 1U;
    }
    for (unsigned index = 0; index < CAN_TX_QUEUE_LENGTH + 1U; ++index) {
        if (!__atomic_exchange_n(&instance->slots[index].busy, 1U, __ATOMIC_ACQUIRE)) {
            slot = &instance->slots[index];
            break;
        }
    }
    err = ESP_ERR_NO_MEM;
    if (slot != NULL) {
        if (len != 0U) memcpy(slot->data, data, len);
        slot->frame = (twai_frame_t){
            .header = {.id = id, .dlc = (uint16_t)len, .ide = extended != 0U},
            .buffer = slot->data,
            .buffer_len = len,
        };
        err = twai_node_transmit(hfdcan->node, &slot->frame, 0);
        if (err != ESP_OK) __atomic_store_n(&slot->busy, 0U, __ATOMIC_RELEASE);
    }
    if (instance != NULL && instance->tx_mutex != NULL) {
        xSemaphoreGive(instance->tx_mutex);
    }
    if (err != ESP_OK) {
        if (instance != NULL) {
            instance->monitor.tx_fail++;
            instance->monitor.last_fail_id = (uint16_t)id;
            instance->monitor.hal_error_code = (uint32_t)err;
        }
        return 1U;
    }
    return 0U;
}

uint8_t BSP_CAN_SendStandard(BSP_CAN_Handle_t *hfdcan, uint16_t id,
                         const uint8_t *data, uint32_t len)
{
    return CAN_SendFrame(hfdcan, id, 0U, data, len);
}

uint8_t BSP_CAN_SendExtended(BSP_CAN_Handle_t *hfdcan, uint32_t id,
                             const uint8_t *data, uint32_t len)
{
    return CAN_SendFrame(hfdcan, id, 1U, data, len);
}

BaseType_t CANTransmit_EnqueueLength(BSP_CAN_Handle_t *hcan,
                                     uint16_t std_id, const uint8_t *data,
                                     uint8_t len)
{
    QueueHandle_t queue = CANTransmit_QueueFor(hcan);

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
    return xQueueSend(queue, &frame, 0U);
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
    return CANTransmit_EnqueueLength(hcan, std_id, data, CAN_FRAME_DATA_MAX);
}

void CANTransmit_U8(BSP_CAN_Handle_t *hcan, uint32_t std_id, uint8_t data[])
{
    (void)BSP_CAN_SendStandard(hcan, (uint16_t)std_id, data, CAN_FRAME_DATA_MAX);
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
    (void)BSP_CAN_SendStandard(hcan, (uint16_t)std_id, data, CAN_FRAME_DATA_MAX);
}
