#include "bsp_gpio.h"

static uint8_t BSP_GPIO_IsValidPin(const BSP_GPIO_Pin_t *pin)
{
    return pin != NULL && pin->port != NULL && pin->pin != 0U;
}

BSP_StatusTypeDef BSP_GPIO_EnableClock(const BSP_GPIO_Pin_t *pin)
{
    GPIO_TypeDef *port = pin != NULL ? pin->port : NULL;

    if (port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    } else if (port == GPIOD) {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    } else if (port == GPIOE) {
        __HAL_RCC_GPIOE_CLK_ENABLE();
    } else if (port == GPIOF) {
        __HAL_RCC_GPIOF_CLK_ENABLE();
    } else if (port == GPIOG) {
        __HAL_RCC_GPIOG_CLK_ENABLE();
    } else if (port == GPIOH) {
        __HAL_RCC_GPIOH_CLK_ENABLE();
#ifdef GPIOI
    } else if (port == GPIOI) {
        __HAL_RCC_GPIOI_CLK_ENABLE();
#endif
    } else if (port == GPIOJ) {
        __HAL_RCC_GPIOJ_CLK_ENABLE();
    } else if (port == GPIOK) {
        __HAL_RCC_GPIOK_CLK_ENABLE();
    } else {
        return BSP_ERROR;
    }
    return BSP_OK;
}

BSP_StatusTypeDef BSP_GPIO_Init(const BSP_GPIO_Config_t *config)
{
    GPIO_InitTypeDef hal_config;

    if (config == NULL || !BSP_GPIO_IsValidPin(&config->pin)) {
        return BSP_ERROR;
    }
    if (BSP_GPIO_EnableClock(&config->pin) != BSP_OK) {
        return BSP_ERROR;
    }

    hal_config.Pin = config->pin.pin;
    hal_config.Mode = config->mode;
    hal_config.Pull = config->pull;
    hal_config.Speed = config->speed;
    hal_config.Alternate = config->alternate;
    HAL_GPIO_Init(config->pin.port, &hal_config);
    return BSP_OK;
}

BSP_StatusTypeDef BSP_GPIO_DeInit(const BSP_GPIO_Pin_t *pin)
{
    if (!BSP_GPIO_IsValidPin(pin)) {
        return BSP_ERROR;
    }
    HAL_GPIO_DeInit(pin->port, pin->pin);
    return BSP_OK;
}

void BSP_GPIO_Write(const BSP_GPIO_Pin_t *pin, BSP_GPIO_Level_t level)
{
    if (!BSP_GPIO_IsValidPin(pin)) {
        return;
    }
    HAL_GPIO_WritePin(pin->port, pin->pin,
                      level == BSP_GPIO_LEVEL_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

BSP_GPIO_Level_t BSP_GPIO_Read(const BSP_GPIO_Pin_t *pin)
{
    if (!BSP_GPIO_IsValidPin(pin)) {
        return BSP_GPIO_LEVEL_LOW;
    }
    return HAL_GPIO_ReadPin(pin->port, pin->pin) == GPIO_PIN_SET
               ? BSP_GPIO_LEVEL_HIGH
               : BSP_GPIO_LEVEL_LOW;
}

void BSP_GPIO_Toggle(const BSP_GPIO_Pin_t *pin)
{
    if (!BSP_GPIO_IsValidPin(pin)) {
        return;
    }
    HAL_GPIO_TogglePin(pin->port, pin->pin);
}

void BSP_GPIO_ExtiClear(uint16_t pin)
{
    if (pin == 0U) {
        return;
    }
    __HAL_GPIO_EXTI_CLEAR_IT(pin);
}

void BSP_GPIO_ExtiHandle(uint16_t pin)
{
    if (pin == 0U) {
        return;
    }
    HAL_GPIO_EXTI_IRQHandler(pin);
}
