#include "app.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "buttonAndLED.h"
#include "main.h"
#include "oledgfx.h"
#include "serial_stream.h"
#include "usart.h"

#define UART_TEST_OLED_DRAW_PERIOD_MS (100U)
#define UART_TEST_DISPLAY_TEXT_CHARS (13U)
#define UART_TEST_IO_BUFFER_SIZE (64U)

static uint8_t s_oledInitOk = 0U;
static char s_uartRxText[UART_TEST_DISPLAY_TEXT_CHARS + 1U] = "";
static char s_uartTxText[UART_TEST_DISPLAY_TEXT_CHARS + 1U] = "";
static uint8_t s_uartRxNewLine = 1U;
static uint8_t s_uartTxNewLine = 1U;
static const char *s_uartStatusText = "OK";

static void UARTTest_DrawFrame(void);
static void UARTTest_ProcessSerial(void);
static void UARTTest_RecordText(char *text,
                                uint8_t *newLine,
                                const uint8_t *data,
                                size_t size);

static void UARTTest_RecordText(char *text,
                                uint8_t *newLine,
                                const uint8_t *data,
                                size_t size)
{
  size_t length = strlen(text);

  for (size_t i = 0U; i < size; i++)
  {
    char displayChar;

    if ((data[i] == '\r') || (data[i] == '\n'))
    {
      *newLine = 1U;
      continue;
    }

    if (*newLine != 0U)
    {
      text[0] = '\0';
      length = 0U;
      *newLine = 0U;
    }

    if ((data[i] >= 32U) && (data[i] <= 126U))
    {
      displayChar = (char)data[i];
    }
    else
    {
      displayChar = '.';
    }

    if (length >= UART_TEST_DISPLAY_TEXT_CHARS)
    {
      (void)memmove(text, &text[1], UART_TEST_DISPLAY_TEXT_CHARS - 1U);
      length = UART_TEST_DISPLAY_TEXT_CHARS - 1U;
    }
    text[length] = displayChar;
    length++;
    text[length] = '\0';
  }
}

static void UARTTest_DrawFrame(void)
{
  (void)OLEDGFX_Clear();

  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, "UART TEST", OLEDGFX_Clip);
  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, "RX:", OLEDGFX_Clip);
  OLEDGFX_ShowString(OLEDGFX_COL_4, OLEDGFX_LINE_2, s_uartRxText, OLEDGFX_Clip);
  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, "TX:", OLEDGFX_Clip);
  OLEDGFX_ShowString(OLEDGFX_COL_4, OLEDGFX_LINE_3, s_uartTxText, OLEDGFX_Clip);
  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, s_uartStatusText, OLEDGFX_Clip);

  (void)OLEDGFX_Submit();
}

static void UARTTest_ProcessSerial(void)
{
  uint8_t buffer[UART_TEST_IO_BUFFER_SIZE];
  serial_event_mask_t events;
  size_t readSize = 0U;
  serial_status_t status;

  events = serial_stream_take_events();
  if ((events & SERIAL_EVENT_RX_OVERFLOW) != 0U)
  {
    s_uartStatusText = "OVF";
    (void)serial_stream_clear_rx_overflow();
  }
  if ((events & SERIAL_EVENT_RX_ERROR) != 0U)
  {
    s_uartStatusText = "RX ERR";
    (void)serial_stream_take_rx_errors();
    if (serial_stream_get_rx_state() == SERIAL_RX_STATE_FAULT)
    {
      (void)serial_stream_recover_rx();
    }
  }
  if ((events & SERIAL_EVENT_TX_ERROR) != 0U)
  {
    s_uartStatusText = "TX ERR";
    (void)serial_stream_take_tx_errors();
    if (serial_stream_get_tx_state() == SERIAL_TX_STATE_FAULT)
    {
      (void)serial_stream_recover_tx();
    }
  }

  if (serial_stream_rx_available() == 0U)
  {
    return;
  }

  status = serial_stream_read(buffer, sizeof(buffer), &readSize);
  if ((status != SERIAL_STATUS_OK) || (readSize == 0U))
  {
    s_uartStatusText = "RX ERR";
    return;
  }

  UARTTest_RecordText(s_uartRxText, &s_uartRxNewLine, buffer, readSize);

  status = serial_stream_try_write(buffer, readSize);
  if (status == SERIAL_STATUS_OK)
  {
    UARTTest_RecordText(s_uartTxText, &s_uartTxNewLine, buffer, readSize);
    s_uartStatusText = "OK";
  }
  else
  {
    s_uartStatusText = "TX ERR";
  }
}

void App_Run(void)
{
  if (serial_stream_init(&huart1) != SERIAL_STATUS_OK)
  {
    Error_Handler();
  }
  if (serial_stream_start() != SERIAL_STATUS_OK)
  {
    Error_Handler();
  }

  LED_SetLED1State(0U);
  LED_SetLED2State(0U);
  LED_SetLED3State(0U);
  LED_SetLED4State(0U);

  if (OLEDGFX_Init() == OLEDGFX_OK)
  {
    s_oledInitOk = 1U;
    UARTTest_DrawFrame();
  }

  {
    static const uint8_t startupMessage[] = "UART echo test ready\r\n";

    if (serial_stream_try_write(startupMessage, sizeof(startupMessage) - 1U) == SERIAL_STATUS_OK)
    {
      UARTTest_RecordText(s_uartTxText,
                          &s_uartTxNewLine,
                          startupMessage,
                          sizeof(startupMessage) - 1U);
    }
    else
    {
      s_uartStatusText = "TX ERR";
    }
  }

  while (1)
  {
    static uint32_t lastBlinkTick = 0U;
    static uint32_t lastOledDrawTick = 0U;
    uint32_t now;

    now = HAL_GetTick();

    UARTTest_ProcessSerial();

    if ((now - lastBlinkTick) >= 500U)
    {
      lastBlinkTick = now;
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_0);
    }

    if (s_oledInitOk != 0U)
    {
      if ((now - lastOledDrawTick) >= UART_TEST_OLED_DRAW_PERIOD_MS)
      {
        lastOledDrawTick = now;
        UARTTest_DrawFrame();
      }

      (void)OLEDGFX_Update();
    }
  }
}

void App_HRTIM_RepetitionEventCallback(void)
{
}
