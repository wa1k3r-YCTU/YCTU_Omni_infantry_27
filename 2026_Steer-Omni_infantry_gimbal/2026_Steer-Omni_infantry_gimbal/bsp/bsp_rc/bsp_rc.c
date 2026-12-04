#include "remote_control.h"
#include "usart.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart == &huart1) remote_control_rx_event(size);
}
