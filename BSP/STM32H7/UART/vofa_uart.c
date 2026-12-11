#include "vofa_uart.h"

BSP_StatusTypeDef VofaJustFloat_Send(const VofaJustFloat_t *frame, UartInstance_t *uart)
{
    size_t size = VofaJustFloat_Size(frame);

    if (uart == NULL)
    {
        return BSP_ERROR;
    }
    if (size == 0U)
    {
        return BSP_OK;
    }
    if (size > UART_TX_BUFFER_SIZE)
    {
        return BSP_ERROR;
    }

    return UART_TransmitDMAEx(uart, VofaJustFloat_Data(frame), (uint16_t)size);
}
