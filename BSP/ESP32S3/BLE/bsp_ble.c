#include "bsp_ble.h"

#include <string.h>

#include "esp_log.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "bsp_ble";

/* Nordic UART 服务及特征 UUID（128 位，小端） */
static const ble_uuid128_t uuid_service =
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
                     0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E);
static const ble_uuid128_t uuid_rx =
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
                     0x93, 0xF3, 0xA3, 0xB5, 0x02, 0x00, 0x40, 0x6E);
static const ble_uuid128_t uuid_tx =
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
                     0x93, 0xF3, 0xA3, 0xB5, 0x03, 0x00, 0x40, 0x6E);

static BSP_BLE_Config_t cfg;
static char device_name[BSP_BLE_DEVICE_NAME_MAX + 1U];
static uint8_t own_addr_type;
static uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t tx_attr_handle;
static volatile uint8_t tx_subscribed;
static volatile uint8_t initialized;

static void BLE_StartAdvertising(void);

static int BLE_AccessRx(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t buf[BSP_BLE_MAX_PAYLOAD];
    uint16_t len = 0U;

    (void)conn;
    (void)attr;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (cfg.on_receive == NULL) {
        return 0;
    }
    if (OS_MBUF_PKTLEN(ctxt->om) > sizeof(buf)) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    cfg.on_receive(cfg.context, buf, len);
    return 0;
}

/* TX 特征只用通知；读请求直接拒绝 */
static int BLE_AccessTx(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn;
    (void)attr;
    (void)ctxt;
    (void)arg;
    return BLE_ATT_ERR_READ_NOT_PERMITTED;
}

static const struct ble_gatt_svc_def gatt_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &uuid_service.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &uuid_rx.u,
                .access_cb = BLE_AccessRx,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &uuid_tx.u,
                .access_cb = BLE_AccessTx,
                .val_handle = &tx_attr_handle,
                .flags = BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 },
        },
    },
    { 0 },
};

static void BLE_NotifyState(uint8_t connected)
{
    if (cfg.on_state != NULL) {
        cfg.on_state(cfg.context, connected);
    }
}

static int BLE_GapEvent(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            conn_handle = event->connect.conn_handle;
            BLE_NotifyState(1U);
        } else {
            BLE_StartAdvertising();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        conn_handle = BLE_HS_CONN_HANDLE_NONE;
        tx_subscribed = 0U;
        BLE_NotifyState(0U);
        BLE_StartAdvertising();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        BLE_StartAdvertising();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == tx_attr_handle) {
            tx_subscribed = event->subscribe.cur_notify ? 1U : 0U;
        }
        break;
    default:
        break;
    }
    return 0;
}

static void BLE_StartAdvertising(void)
{
    struct ble_hs_adv_fields fields;
    struct ble_gap_adv_params params;
    int rc;

    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (const uint8_t *)device_name;
    fields.name_len = (uint8_t)strlen(device_name);
    fields.name_is_complete = 1;
    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv set fields failed: %d", rc);
        return;
    }

    memset(&params, 0, sizeof(params));
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &params, BLE_GapEvent, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "adv start failed: %d", rc);
    }
}

static void BLE_OnSync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0 || ble_hs_id_infer_auto(0, &own_addr_type) != 0) {
        ESP_LOGE(TAG, "address setup failed");
        return;
    }
    BLE_StartAdvertising();
}

static void BLE_HostTask(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

BSP_StatusTypeDef BSP_BLE_Init(const BSP_BLE_Config_t *config)
{
    const char *name;

    if (config == NULL || initialized != 0U) {
        return BSP_ERROR;
    }
    cfg = *config;
    name = (config->device_name != NULL) ? config->device_name : "station";
    strncpy(device_name, name, BSP_BLE_DEVICE_NAME_MAX);
    device_name[BSP_BLE_DEVICE_NAME_MAX] = '\0';

    if (nimble_port_init() != ESP_OK) {
        return BSP_ERROR;
    }
    ble_hs_cfg.sync_cb = BLE_OnSync;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_gatts_count_cfg(gatt_services) != 0 || ble_gatts_add_svcs(gatt_services) != 0) {
        nimble_port_deinit();
        return BSP_ERROR;
    }
    if (ble_svc_gap_device_name_set(device_name) != 0) {
        nimble_port_deinit();
        return BSP_ERROR;
    }

    nimble_port_freertos_init(BLE_HostTask);
    initialized = 1U;
    return BSP_OK;
}

void BSP_BLE_Deinit(void)
{
    if (initialized == 0U) {
        return;
    }
    (void)nimble_port_stop();
    nimble_port_deinit();
    conn_handle = BLE_HS_CONN_HANDLE_NONE;
    tx_subscribed = 0U;
    initialized = 0U;
}

BSP_StatusTypeDef BSP_BLE_Transmit(const uint8_t *data, uint16_t size)
{
    struct os_mbuf *om;

    if (data == NULL || size == 0U || size > BSP_BLE_MAX_PAYLOAD || initialized == 0U) {
        return BSP_ERROR;
    }
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE || tx_subscribed == 0U) {
        return BSP_BUSY;
    }
    om = ble_hs_mbuf_from_flat(data, size);
    if (om == NULL) {
        return BSP_BUSY;
    }
    /* ble_gatts_notify_custom 接管 om，成功或失败都会释放 */
    return (ble_gatts_notify_custom(conn_handle, tx_attr_handle, om) == 0) ? BSP_OK : BSP_BUSY;
}

uint8_t BSP_BLE_IsConnected(void)
{
    return (conn_handle != BLE_HS_CONN_HANDLE_NONE) ? 1U : 0U;
}
