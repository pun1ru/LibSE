#include "../../BSP/STM32H7/bsp_handles.h"
#include "bmi088_middleware.h"
#include "spi.h"
#include "gpio.h"
#include "bsp_timer.h"
extern BSP_SPI_Handle_t hspi1;

void BMI088_delay_ms(uint16_t ms)
{
   BSP_Timer_Delay(ms / 1e3f);
}

void BMI088_delay_us(uint16_t us)
{
		BSP_Timer_Delay(us / 1e6f);
    
}

void BMI088_ACCEL_NS_L(void)
{
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_RESET);
}
void BMI088_ACCEL_NS_H(void)
{
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
}

void BMI088_GYRO_NS_L(void)
{
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_RESET);
}
void BMI088_GYRO_NS_H(void)
{
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);
}

uint8_t BMI088_read_write_byte(uint8_t txdata)
{
    uint8_t rx_data;
    HAL_SPI_TransmitReceive(&hspi2, &txdata, &rx_data, 1, 1000);
    return rx_data;
}

