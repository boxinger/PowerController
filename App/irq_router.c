#include "hrtim.h"
#include "i2c.h"
#include "oledgfx.h"
#include "scheduler.h"
#include "serial_stream.h"
#include "tim.h"
#include "usart.h"

__weak void App_HRTIM_RepetitionEventCallback(void)
{
  
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    OLEDGFX_TxCpltCallback();
  }
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    OLEDGFX_TxCpltCallback();
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    OLEDGFX_ErrorCallback();
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    serial_stream_irq_tx_complete();
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    serial_stream_irq_rx_event(Size, HAL_UARTEx_GetRxEventType(huart));
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint32_t uart_error = huart->ErrorCode;

    serial_stream_irq_uart_error(uart_error);
    if ((uart_error & HAL_UART_ERROR_DMA) != 0U)
    {
      if (huart->hdmatx != NULL)
      {
        serial_stream_irq_tx_dma_error(huart->hdmatx->ErrorCode);
      }
      if (huart->hdmarx != NULL)
      {
        serial_stream_irq_rx_dma_error(huart->hdmarx->ErrorCode);
      }
    }
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6){
        Scheduler_TIMPeriodElapsedCallback();
    }
}

void HAL_HRTIM_RepetitionEventCallback(HRTIM_HandleTypeDef *hhrtim,
                                       uint32_t TimerIdx)
{
  App_HRTIM_RepetitionEventCallback();
}
