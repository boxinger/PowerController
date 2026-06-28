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
#include "oledgfx.h"
#include "PWM.h"
#include "analogOutput.h"
#include "buttonAndLED.h"
#include "sample.h"
#include "voloop_pll.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define PLL_UPDATE_FREQUENCY_HZ (10000U)
#define PLL_HRTIM_CALLBACK_DIVIDER (5U)
#define PLL_NOMINAL_FREQUENCY_HZ (50.0f)
#define PLL_OUTPUT_PEAK_VOLTAGE (0.7f)
#define PLL_OUTPUT_CENTER_VOLTAGE (AnalogOutput_VoltageReference * 0.5f)
#define PLL_OLED_DRAW_PERIOD_MS (200U)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

typedef struct {
  PLL_StateTypeDef state;
  PLL_LockStateTypeDef lockState;
  float frequencyHz;
  float dcOffsetVoltage;
  float inputPeakVoltage;
} PLL_DisplaySnapshotTypeDef;

static uint8_t s_oledInitOk = 0U;
static PLL_HandleTypeDef s_pll = {0};
static volatile uint8_t s_pllEnabled = 0U;
static volatile PLL_DisplaySnapshotTypeDef s_pllSnapshot = {
  .state = PLL_RESET,
  .lockState = PLL_UNLOCKED,
  .frequencyHz = PLL_NOMINAL_FREQUENCY_HZ,
  .dcOffsetVoltage = 0.0f,
  .inputPeakVoltage = 0.0f,
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static uint32_t App_EnterCritical(void);
static void App_ExitCritical(uint32_t primask);
static void PLLApp_DrawFrame(void);
static void PLLApp_Init(void);
static const char* PLLApp_GetStatusText(PLL_StateTypeDef state,
                                        PLL_LockStateTypeDef lockState);
static PLL_DisplaySnapshotTypeDef PLLApp_GetDisplaySnapshot(void);
static void PLLApp_UpdateDisplaySnapshot(float inputVoltage);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static uint32_t App_EnterCritical(void)
{
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();

  return primask;
}

static void App_ExitCritical(uint32_t primask)
{
  if (primask == 0U) {
    __enable_irq();
  }
}

static const char* PLLApp_GetStatusText(PLL_StateTypeDef state,
                                        PLL_LockStateTypeDef lockState)
{
  if (state == PLL_ERROR) {
    return "ERR";
  }
  if (state != PLL_RUNNING) {
    return "STOP";
  }
  if (lockState == PLL_LOCKED) {
    return "LOCK";
  }
  if (lockState == PLL_NO_SIGNAL) {
    return "NO SIG";
  }

  return "RUN";
}

static PLL_DisplaySnapshotTypeDef PLLApp_GetDisplaySnapshot(void)
{
  uint32_t primask;
  PLL_DisplaySnapshotTypeDef snapshot;

  primask = App_EnterCritical();
  snapshot = s_pllSnapshot;
  App_ExitCritical(primask);

  return snapshot;
}

static void PLLApp_UpdateDisplaySnapshot(float inputVoltage)
{
  s_pllSnapshot.state = VOLOOP_PLL_GetState(&s_pll);
  s_pllSnapshot.lockState = VOLOOP_PLL_IsLocked(&s_pll);
  s_pllSnapshot.frequencyHz = VOLOOP_PLL_GetFrequency(&s_pll);
  s_pllSnapshot.dcOffsetVoltage = s_pll.dcValue;
  s_pllSnapshot.inputPeakVoltage = s_pll.peakValue;
  (void)inputVoltage;
}

static void PLLApp_DrawFrame(void)
{
  PLL_DisplaySnapshotTypeDef snapshot = PLLApp_GetDisplaySnapshot();

  (void)OLEDGFX_Clear();

  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, "PLL", OLEDGFX_Clip);
  OLEDGFX_ShowString(OLEDGFX_COL_5,
                     OLEDGFX_LINE_1,
                     PLLApp_GetStatusText(snapshot.state, snapshot.lockState),
                     OLEDGFX_Clip);

  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, "F:", OLEDGFX_Clip);
  OLEDGFX_ShowFloat(OLEDGFX_COL_4, OLEDGFX_LINE_2, snapshot.frequencyHz, 2U, 2U);
  OLEDGFX_ShowString(OLEDGFX_COL_11, OLEDGFX_LINE_2, "Hz", OLEDGFX_Clip);

  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, "OUT A:", OLEDGFX_Clip);
  OLEDGFX_ShowFloat(OLEDGFX_COL_8, OLEDGFX_LINE_3, PLL_OUTPUT_PEAK_VOLTAGE, 1U, 2U);
  OLEDGFX_ShowString(OLEDGFX_COL_13, OLEDGFX_LINE_3, "V", OLEDGFX_Clip);

  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, "DC", OLEDGFX_Clip);
  OLEDGFX_ShowFloat(OLEDGFX_COL_4, OLEDGFX_LINE_4, snapshot.dcOffsetVoltage, 1U, 2U);
  OLEDGFX_ShowString(OLEDGFX_COL_8, OLEDGFX_LINE_4, "PK", OLEDGFX_Clip);
  OLEDGFX_ShowFloat(OLEDGFX_COL_11, OLEDGFX_LINE_4, snapshot.inputPeakVoltage, 1U, 2U);

  (void)OLEDGFX_Submit();
}

static void PLLApp_Init(void)
{
  PID_InitTypeDef loopFilterInit = {
    .mode = PID_Continue,
    .init.Continue = {
      .Kp = 8.0f,
      .Ki = 50.0f,
      .Kd = 0.0f,
      .triggerFrequency = PLL_UPDATE_FREQUENCY_HZ,
    },
  };
  NCO_InitTypeDef ncoInit = {
    .triggerFrequency = PLL_UPDATE_FREQUENCY_HZ,
    .initialFrequency = PLL_NOMINAL_FREQUENCY_HZ,
    .initialRad = 0.0f,
  };
  PLL_InitTypeDef pllInit = {
    .LoopFilterInit = &loopFilterInit,
    .NCOInit = &ncoInit,
    .triggerFrequency = (float)PLL_UPDATE_FREQUENCY_HZ,
  };

  AnalogOutput_SetVoltage(PLL_OUTPUT_CENTER_VOLTAGE);

  if (VOLOOP_PLL_Init(&s_pll, &pllInit) != VOLOOP_OK) {
    s_pllEnabled = 0U;
    s_pllSnapshot.state = PLL_ERROR;
    return;
  }

  if (VOLOOP_PLL_Start(&s_pll) != VOLOOP_OK) {
    s_pllEnabled = 0U;
    s_pllSnapshot.state = PLL_ERROR;
    return;
  }

  s_pllEnabled = 1U;
  PLLApp_UpdateDisplaySnapshot(0.0f);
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

  LED_SetLED1State(0U);
  LED_SetLED2State(0U);
  LED_SetLED3State(0U);
  LED_SetLED4State(0U);

  AnalogOutput_Init();
  if (Sample_Init() != SAMPLE_OK)
  {
    s_pllSnapshot.state = PLL_ERROR;
  }
  else
  {
    PLLApp_Init();
  }

  (void)PWM_MasterStart();

  if (OLEDGFX_Init() == OLEDGFX_OK)
  {
    s_oledInitOk = 1U;
    PLLApp_DrawFrame();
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

    if ((now - lastBlinkTick) >= 500U)
    {
      lastBlinkTick = now;
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_0);
    }

    if (s_oledInitOk != 0U)
    {
      if ((now - lastOledDrawTick) >= PLL_OLED_DRAW_PERIOD_MS)
      {
        lastOledDrawTick = now;
        PLLApp_DrawFrame();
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
  static uint8_t hrtimCallbackDivider = 0U;
  PLL_InputTypeDef pllInput;
  float inputVoltage;
  float sine;
  float outputVoltage;

  hrtimCallbackDivider++;
  if (hrtimCallbackDivider < PLL_HRTIM_CALLBACK_DIVIDER) {
    return;
  }
  hrtimCallbackDivider = 0U;

  LED_SetLED1State(1U);

  if (s_pllEnabled == 0U) {
    LED_SetLED1State(0U);
    return;
  }

  inputVoltage = Sample_GetPinVoltage(Sample_CH7);
  pllInput.InputVoltage = inputVoltage;

  if (VOLOOP_PLL_Sync(&s_pll, &pllInput) != VOLOOP_OK) {
    s_pllEnabled = 0U;
    s_pllSnapshot.state = PLL_ERROR;
    AnalogOutput_SetVoltage(PLL_OUTPUT_CENTER_VOLTAGE);
    LED_SetLED1State(0U);
    return;
  }

  sine = VOLOOP_NCO_GetSine(&s_pll.NCO);
  outputVoltage = PLL_OUTPUT_CENTER_VOLTAGE + (PLL_OUTPUT_PEAK_VOLTAGE * sine);
  AnalogOutput_SetVoltage(outputVoltage);
  PLLApp_UpdateDisplaySnapshot(inputVoltage);
  LED_SetLED1State(0U);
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
