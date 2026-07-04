/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "hrtim.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>

#include "oledgfx.h"
#include "buttonAndLED.h"
#include "serial_stream.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define UART_TEST_OLED_DRAW_PERIOD_MS (100U)
#define UART_TEST_DISPLAY_TEXT_CHARS (13U)
#define UART_TEST_IO_BUFFER_SIZE (64U)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static uint8_t s_oledInitOk = 0U;
static char s_uartRxText[UART_TEST_DISPLAY_TEXT_CHARS + 1U] = "";
static char s_uartTxText[UART_TEST_DISPLAY_TEXT_CHARS + 1U] = "";
static uint8_t s_uartRxNewLine = 1U;
static uint8_t s_uartTxNewLine = 1U;
static const char *s_uartStatusText = "OK";

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void UARTTest_DrawFrame(void);
static void UARTTest_ProcessSerial(void);
static void UARTTest_RecordText(char *text,
                                uint8_t *newLine,
                                const uint8_t *data,
                                size_t size);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_HRTIM1_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_DAC1_Init();
  /* USER CODE BEGIN 2 */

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

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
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

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void App_HRTIM_RepetitionEventCallback(void)
{
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
