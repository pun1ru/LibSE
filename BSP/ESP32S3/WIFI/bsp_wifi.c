#include "bsp_wifi.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

static const char *TAG = "bsp_wifi";

static BSP_WiFi_Config_t cfg;
static esp_netif_t *sta_netif;
static esp_event_handler_instance_t wifi_handler;
static esp_event_handler_instance_t ip_handler;
static volatile BSP_WiFi_State_t state = BSP_WIFI_DISCONNECTED;
static volatile uint32_t current_ip;
static uint8_t retry_count;
static uint8_t initialized;

static void WiFi_SetState(BSP_WiFi_State_t new_state, uint32_t ip)
{
    state = new_state;
    current_ip = ip;
    if (cfg.on_state != NULL) {
        cfg.on_state(cfg.context, new_state, ip);
    }
}

static void WiFi_EventHandler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        WiFi_SetState(BSP_WIFI_CONNECTING, 0U);
        (void)esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (cfg.max_retry == 0U || retry_count < cfg.max_retry) {
            if (retry_count < UINT8_MAX) {
                retry_count++;
            }
            WiFi_SetState(BSP_WIFI_CONNECTING, 0U);
            (void)esp_wifi_connect();
        } else {
            ESP_LOGW(TAG, "give up after %u retries", (unsigned)retry_count);
            WiFi_SetState(BSP_WIFI_DISCONNECTED, 0U);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = (const ip_event_got_ip_t *)data;

        retry_count = 0U;
        WiFi_SetState(BSP_WIFI_CONNECTED, event->ip_info.ip.addr);
    }
}

BSP_StatusTypeDef BSP_WiFi_Init(const BSP_WiFi_Config_t *config)
{
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    wifi_config_t sta;
    esp_err_t err;

    if (config == NULL || config->ssid == NULL || config->ssid[0] == '\0' ||
        strlen(config->ssid) > BSP_WIFI_SSID_MAX ||
        (config->password != NULL && strlen(config->password) > BSP_WIFI_PASSWORD_MAX) ||
        initialized != 0U) {
        return BSP_ERROR;
    }
    cfg = *config;
    retry_count = 0U;

    err = esp_netif_init();
    if (err != ESP_OK) {
        return BSP_ERROR;
    }
    /* 默认事件循环可能已被别处创建，已存在不算错误 */
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return BSP_ERROR;
    }
    sta_netif = esp_netif_create_default_wifi_sta();
    if (sta_netif == NULL || esp_wifi_init(&init) != ESP_OK) {
        return BSP_ERROR;
    }

    if (esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, WiFi_EventHandler,
                                            NULL, &wifi_handler) != ESP_OK ||
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, WiFi_EventHandler,
                                            NULL, &ip_handler) != ESP_OK) {
        BSP_WiFi_Deinit();
        return BSP_ERROR;
    }

    memset(&sta, 0, sizeof(sta));
    strncpy((char *)sta.sta.ssid, config->ssid, sizeof(sta.sta.ssid) - 1U);
    if (config->password != NULL && config->password[0] != '\0') {
        strncpy((char *)sta.sta.password, config->password, sizeof(sta.sta.password) - 1U);
        sta.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        sta.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }

    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_STA, &sta) != ESP_OK ||
        esp_wifi_start() != ESP_OK) {
        BSP_WiFi_Deinit();
        return BSP_ERROR;
    }
    initialized = 1U;
    return BSP_OK;
}

void BSP_WiFi_Deinit(void)
{
    if (wifi_handler != NULL) {
        (void)esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_handler);
        wifi_handler = NULL;
    }
    if (ip_handler != NULL) {
        (void)esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_handler);
        ip_handler = NULL;
    }
    (void)esp_wifi_stop();
    (void)esp_wifi_deinit();
    if (sta_netif != NULL) {
        esp_netif_destroy_default_wifi(sta_netif);
        sta_netif = NULL;
    }
    state = BSP_WIFI_DISCONNECTED;
    current_ip = 0U;
    initialized = 0U;
}

BSP_WiFi_State_t BSP_WiFi_GetState(void)
{
    return state;
}

uint32_t BSP_WiFi_GetIp(void)
{
    return current_ip;
}
