#include "bsp_gpio.h"

#include "esp_attr.h"
#include "esp_timer.h"

#define BSP_GPIO_EXTI_MAX GPIO_NUM_MAX

static BSP_GPIO_ExtiCallback_t exti_callback[BSP_GPIO_EXTI_MAX];
static void *exti_context[BSP_GPIO_EXTI_MAX];
static uint8_t isr_service_installed;

uint32_t BSP_GetTickMs(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* 不用 GPIO_IS_VALID_GPIO：它内部的 >= 0 比较在无符号枚举上会触发 -Werror=type-limits */
static uint8_t BSP_GPIO_IsValidNum(uint32_t num)
{
    return num < (uint32_t)GPIO_NUM_MAX && GPIO_IS_VALID_GPIO((int)num);
}

static uint8_t BSP_GPIO_IsValidPin(const BSP_GPIO_Pin_t *pin)
{
    return pin != NULL && BSP_GPIO_IsValidNum((uint32_t)pin->num);
}

HAL_StatusTypeDef BSP_GPIO_EnableClock(const BSP_GPIO_Pin_t *pin)
{
    return BSP_GPIO_IsValidPin(pin) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef BSP_GPIO_Init(const BSP_GPIO_Config_t *config)
{
    if (config == NULL || !BSP_GPIO_IsValidPin(&config->pin)) {
        return HAL_ERROR;
    }

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << config->pin.num,
        .mode = config->mode,
        .pull_up_en = (config->pull == GPIO_PULLUP_ONLY ||
                       config->pull == GPIO_PULLUP_PULLDOWN)
                          ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = (config->pull == GPIO_PULLDOWN_ONLY ||
                         config->pull == GPIO_PULLUP_PULLDOWN)
                            ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type = config->intr,
    };
    return gpio_config(&io) == ESP_OK ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef BSP_GPIO_DeInit(const BSP_GPIO_Pin_t *pin)
{
    if (!BSP_GPIO_IsValidPin(pin)) {
        return HAL_ERROR;
    }
    if (isr_service_installed) {
        (void)gpio_isr_handler_remove(pin->num);
    }
    exti_callback[pin->num] = NULL;
    exti_context[pin->num] = NULL;
    return gpio_reset_pin(pin->num) == ESP_OK ? HAL_OK : HAL_ERROR;
}

void BSP_GPIO_Write(const BSP_GPIO_Pin_t *pin, BSP_GPIO_Level_t level)
{
    if (BSP_GPIO_IsValidPin(pin)) {
        gpio_set_level(pin->num, level == BSP_GPIO_LEVEL_HIGH ? 1 : 0);
    }
}

BSP_GPIO_Level_t BSP_GPIO_Read(const BSP_GPIO_Pin_t *pin)
{
    if (!BSP_GPIO_IsValidPin(pin)) {
        return BSP_GPIO_LEVEL_LOW;
    }
    return gpio_get_level(pin->num) ? BSP_GPIO_LEVEL_HIGH : BSP_GPIO_LEVEL_LOW;
}

void BSP_GPIO_Toggle(const BSP_GPIO_Pin_t *pin)
{
    if (BSP_GPIO_IsValidPin(pin)) {
        gpio_set_level(pin->num, gpio_get_level(pin->num) ? 0 : 1);
    }
}

static void IRAM_ATTR BSP_GPIO_IsrTrampoline(void *arg)
{
    uint32_t num = (uint32_t)(uintptr_t)arg;

    if (exti_callback[num] != NULL) {
        exti_callback[num](exti_context[num]);
    }
}

HAL_StatusTypeDef BSP_GPIO_ExtiAttach(const BSP_GPIO_Pin_t *pin,
                                      BSP_GPIO_ExtiCallback_t callback,
                                      void *context)
{
    if (!BSP_GPIO_IsValidPin(pin) || callback == NULL) {
        return HAL_ERROR;
    }
    if (!isr_service_installed) {
        esp_err_t err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return HAL_ERROR;
        }
        isr_service_installed = 1U;
    }
    exti_callback[pin->num] = callback;
    exti_context[pin->num] = context;
    if (gpio_isr_handler_add(pin->num, BSP_GPIO_IsrTrampoline,
                             (void *)(uintptr_t)pin->num) != ESP_OK) {
        return HAL_ERROR;
    }
    return gpio_intr_enable(pin->num) == ESP_OK ? HAL_OK : HAL_ERROR;
}

void BSP_GPIO_ExtiClear(uint16_t pin)
{
    if (BSP_GPIO_IsValidNum(pin)) {
        (void)gpio_intr_disable((gpio_num_t)pin);
    }
}

void BSP_GPIO_ExtiHandle(uint16_t pin)
{
    if (pin < BSP_GPIO_EXTI_MAX && exti_callback[pin] != NULL) {
        exti_callback[pin](exti_context[pin]);
    }
}
