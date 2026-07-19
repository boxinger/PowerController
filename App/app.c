#include "app.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "PWM.h"
#include "main.h"
#include "oledgfx.h"
#include "sample.h"
#include "serial_stream.h"
#include "usart.h"
#include "vfr_single_point.h"

/* Avoid inheriting the weak callback attribute from scheduler.h here. */
void Scheduler_Init(void);

#define VFR_TEST_SAMPLE_RATE_HZ (50000.0f)
#define VFR_TEST_FREQUENCY_HZ (100.0f)
#define VFR_TEST_MODULATION_BIAS (0.5f)
#define VFR_TEST_MODULATION_AMPLITUDE (0.1f)
#define VFR_TEST_WARMUP_CYCLES (50U)
#define VFR_TEST_MEASURE_CYCLES (100U)
#define VFR_TEST_MIN_SAMPLES_PER_CYCLE (32U)
#define VFR_TEST_MAX_SAMPLES_PER_POINT (UINT32_MAX)
#define VFR_TEST_VOLTAGE_ABS_LIMIT (50.0f)
#define VFR_TEST_GAIN_FLOOR (1.0e-12f)

#define VFR_TEST_DUTY_MIN (VFR_TEST_MODULATION_BIAS - VFR_TEST_MODULATION_AMPLITUDE)
#define VFR_TEST_DUTY_MAX (VFR_TEST_MODULATION_BIAS + VFR_TEST_MODULATION_AMPLITUDE)
#define VFR_TEST_DUTY_TOLERANCE (0.0001f)
#define VFR_TEST_REPORT_BUFFER_SIZE (384U)
#define VFR_TEST_NOTICE_BUFFER_SIZE (192U)
#define VFR_TEST_DISPLAY_BUFFER_SIZE (24U)
#define VFR_TEST_DISPLAY_PERIOD_MS (200U)

typedef enum {
  VFR_TEST_STATE_IDLE = 0U,
  VFR_TEST_STATE_ARMED,
  VFR_TEST_STATE_RUNNING,
  VFR_TEST_STATE_COMPLETE_PENDING,
  VFR_TEST_STATE_FAULT_PENDING,
  VFR_TEST_STATE_FAULT_LATCHED
} VFR_TestState;

static const VFR_SinglePointConfig s_vfrConfig = {
  .sample_rate_hz = VFR_TEST_SAMPLE_RATE_HZ,
  .frequency_hz = VFR_TEST_FREQUENCY_HZ,
  .modulation_bias = VFR_TEST_MODULATION_BIAS,
  .modulation_amplitude = VFR_TEST_MODULATION_AMPLITUDE,
  .warmup_cycles = VFR_TEST_WARMUP_CYCLES,
  .measure_cycles = VFR_TEST_MEASURE_CYCLES,
  .min_samples_per_cycle = VFR_TEST_MIN_SAMPLES_PER_CYCLE,
  .max_samples_per_point = VFR_TEST_MAX_SAMPLES_PER_POINT,
  .voltage_abs_limit = VFR_TEST_VOLTAGE_ABS_LIMIT,
  .gain_floor = VFR_TEST_GAIN_FLOOR,
};

static VFR_SinglePointHandle s_vfrHandle;
static volatile VFR_TestState s_testState = VFR_TEST_STATE_IDLE;
static volatile VFR_SinglePointStatus s_terminalStatus = VFR_SINGLE_POINT_OK;
static volatile uint8_t s_startRequested = 0U;
static volatile uint8_t s_pwmEnabled = 0U;
static volatile float s_minSuggestedDuty = VFR_TEST_MODULATION_BIAS;
static volatile float s_maxSuggestedDuty = VFR_TEST_MODULATION_BIAS;
static volatile VFR_SinglePointState s_displayMeasurementState = VFR_SINGLE_POINT_RESET;
static volatile uint32_t s_displayMeasurementIndex = 0U;
static volatile uint8_t s_displayRefreshRequested = 1U;

static uint8_t s_readyNoticePending = 1U;
static uint8_t s_startNoticePending = 0U;
static char s_reportBuffer[VFR_TEST_REPORT_BUFFER_SIZE];
static char s_noticeBuffer[VFR_TEST_NOTICE_BUFFER_SIZE];
static uint8_t s_oledAvailable = 0U;
static uint8_t s_displayRunFinished = 0U;
static uint8_t s_displayRunPassed = 0U;
static uint8_t s_displayResultAvailable = 0U;
static uint32_t s_displayWarmupSamples = 0U;
static uint32_t s_displayMeasureSamples = 0U;
static uint32_t s_lastDisplayTick = 0U;
static VFR_SinglePointResult s_displayResult;

static void VFRTest_Begin(void);
static void VFRTest_DrawDisplay(void);
static uint32_t VFRTest_GetMagnitude(int32_t value);
static int32_t VFRTest_ScaleFloat(float value, float scale);
static void VFRTest_ServiceDisplay(void);
static void VFRTest_ServiceNotices(void);
static void VFRTest_ServiceSerialErrors(void);
static void VFRTest_ServiceTerminalReport(void);
static uint8_t VFRTest_TryWrite(const char *text);
static void VFRTest_UpdateDuty(float duty);
static void VFRTest_StopFromInterrupt(VFR_TestState terminalState,
                                      VFR_SinglePointStatus status);

static uint8_t VFRTest_TryWrite(const char *text)
{
  size_t length;

  if (text == NULL)
  {
    return 0U;
  }

  length = strlen(text);
  return (serial_stream_try_write((const uint8_t *)text, length) == SERIAL_STATUS_OK) ? 1U : 0U;
}

static int32_t VFRTest_ScaleFloat(float value, float scale)
{
  if (!isfinite(value) || !isfinite(scale))
  {
    return 0;
  }

  return (int32_t)lroundf(value * scale);
}

static uint32_t VFRTest_GetMagnitude(int32_t value)
{
  uint32_t magnitude;

  if (value < 0)
  {
    magnitude = (uint32_t)(-(value + 1));
    return magnitude + 1U;
  }

  return (uint32_t)value;
}

static void VFRTest_UpdateDuty(float duty)
{
  if (duty < s_minSuggestedDuty)
  {
    s_minSuggestedDuty = duty;
  }
  if (duty > s_maxSuggestedDuty)
  {
    s_maxSuggestedDuty = duty;
  }

  PWM_SetDutyCycle(PWM_TIMERA, duty);
}

static void VFRTest_StopFromInterrupt(VFR_TestState terminalState,
                                      VFR_SinglePointStatus status)
{
  PWM_Stop(PWM_TIMERA);
  s_pwmEnabled = 0U;
  s_terminalStatus = status;
  s_displayRefreshRequested = 1U;
  __DMB();
  s_testState = terminalState;
}

static void VFRTest_Begin(void)
{
  VFR_SinglePointStatus status;
  uint32_t primask;

  status = VFR_SinglePointInit(&s_vfrHandle, &s_vfrConfig);
  if (status != VFR_SINGLE_POINT_OK)
  {
    s_terminalStatus = status;
    s_displayRefreshRequested = 1U;
    s_testState = VFR_TEST_STATE_FAULT_PENDING;
    return;
  }

  s_minSuggestedDuty = VFR_TEST_MODULATION_BIAS;
  s_maxSuggestedDuty = VFR_TEST_MODULATION_BIAS;
  s_terminalStatus = VFR_SINGLE_POINT_OK;
  s_displayMeasurementState = VFR_SINGLE_POINT_RESET;
  s_displayMeasurementIndex = 0U;
  s_displayRunFinished = 0U;
  s_displayRunPassed = 0U;
  s_displayResultAvailable = 0U;
  s_displayWarmupSamples = s_vfrHandle.warmup_samples;
  s_displayMeasureSamples = s_vfrHandle.measure_samples;
  s_displayResult = (VFR_SinglePointResult){ 0 };

  PWM_SetDutyCycle(PWM_TIMERA, VFR_TEST_MODULATION_BIAS);
  primask = __get_PRIMASK();
  __disable_irq();
  PWM_Start(PWM_TIMERA);
  s_pwmEnabled = 1U;
  __DMB();
  s_testState = VFR_TEST_STATE_ARMED;
  if (primask == 0U)
  {
    __enable_irq();
  }
  s_startNoticePending = 1U;
  s_displayRefreshRequested = 1U;
}

static void VFRTest_DrawDisplay(void)
{
  char line[VFR_TEST_DISPLAY_BUFFER_SIZE];
  VFR_TestState state = s_testState;
  uint32_t progress = 0U;
  int32_t frequencyDeciHz = VFRTest_ScaleFloat(s_vfrConfig.frequency_hz, 10.0f);
  uint32_t frequencyMagnitude = VFRTest_GetMagnitude(frequencyDeciHz);

  (void)OLEDGFX_Clear();

  if (state == VFR_TEST_STATE_ARMED)
  {
    (void)snprintf(line, sizeof(line), "S:START");
  }
  else if (state == VFR_TEST_STATE_RUNNING)
  {
    VFR_SinglePointState measurementState = s_displayMeasurementState;
    uint32_t measurementIndex = s_displayMeasurementIndex;

    if (measurementState == VFR_SINGLE_POINT_MEASURING)
    {
      if (s_displayMeasureSamples > 0U)
      {
        progress = (uint32_t)(((uint64_t)measurementIndex * 100U) /
                              s_displayMeasureSamples);
      }
      (void)snprintf(line, sizeof(line), "S:MEASURE %3lu%%", (unsigned long)progress);
    }
    else
    {
      if (s_displayWarmupSamples > 0U)
      {
        progress = (uint32_t)(((uint64_t)measurementIndex * 100U) /
                              s_displayWarmupSamples);
      }
      (void)snprintf(line, sizeof(line), "S:WARMUP %3lu%%", (unsigned long)progress);
    }
  }
  else if ((state == VFR_TEST_STATE_FAULT_PENDING) ||
           (state == VFR_TEST_STATE_FAULT_LATCHED))
  {
    (void)snprintf(line, sizeof(line), "S:FAULT");
  }
  else if (s_displayRunFinished != 0U)
  {
    (void)snprintf(line, sizeof(line), "S:%s", (s_displayRunPassed != 0U) ? "PASS" : "FAIL");
  }
  else
  {
    (void)snprintf(line, sizeof(line), "S:READY");
  }

  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, line, OLEDGFX_Clip);
  (void)snprintf(line,
                 sizeof(line),
                 "F:%lu.%01luHz",
                 (unsigned long)(frequencyMagnitude / 10U),
                 (unsigned long)(frequencyMagnitude % 10U));
  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);

  if ((s_displayResultAvailable != 0U) &&
      (state != VFR_TEST_STATE_FAULT_PENDING) &&
      (state != VFR_TEST_STATE_FAULT_LATCHED))
  {
    int32_t gainCentiDb = VFRTest_ScaleFloat(s_displayResult.gain_db, 100.0f);
    int32_t phaseDeciDeg = VFRTest_ScaleFloat(s_displayResult.phase_deg, 10.0f);
    uint32_t gainMagnitude = VFRTest_GetMagnitude(gainCentiDb);
    uint32_t phaseMagnitude = VFRTest_GetMagnitude(phaseDeciDeg);

    (void)snprintf(line,
                   sizeof(line),
                   "G:%c%lu.%02lu dB",
                   (gainCentiDb < 0) ? '-' : '+',
                   (unsigned long)(gainMagnitude / 100U),
                   (unsigned long)(gainMagnitude % 100U));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, line, OLEDGFX_Clip);

    (void)snprintf(line,
                   sizeof(line),
                   "P:%c%lu.%01lu deg",
                   (phaseDeciDeg < 0) ? '-' : '+',
                   (unsigned long)(phaseMagnitude / 10U),
                   (unsigned long)(phaseMagnitude % 10U));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, line, OLEDGFX_Clip);
  }
  else
  {
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, "G:-- dB", OLEDGFX_Clip);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, "P:-- deg", OLEDGFX_Clip);
  }

  (void)OLEDGFX_Submit();
}

static void VFRTest_ServiceDisplay(void)
{
  uint32_t now;

  if (s_oledAvailable == 0U)
  {
    return;
  }

  now = HAL_GetTick();
  if ((s_displayRefreshRequested == 0U) &&
      ((now - s_lastDisplayTick) < VFR_TEST_DISPLAY_PERIOD_MS))
  {
    return;
  }

  s_displayRefreshRequested = 0U;
  s_lastDisplayTick = now;
  VFRTest_DrawDisplay();
}

static void VFRTest_ServiceSerialErrors(void)
{
  serial_event_mask_t events = serial_stream_take_events();

  if ((events & SERIAL_EVENT_RX_OVERFLOW) != 0U)
  {
    (void)serial_stream_clear_rx_overflow();
  }
  if ((events & SERIAL_EVENT_RX_ERROR) != 0U)
  {
    (void)serial_stream_take_rx_errors();
    if (serial_stream_get_rx_state() == SERIAL_RX_STATE_FAULT)
    {
      (void)serial_stream_recover_rx();
    }
  }
  if ((events & SERIAL_EVENT_TX_ERROR) != 0U)
  {
    (void)serial_stream_take_tx_errors();
    if (serial_stream_get_tx_state() == SERIAL_TX_STATE_FAULT)
    {
      (void)serial_stream_recover_tx();
    }
  }
}

static void VFRTest_ServiceNotices(void)
{
  int length;
  int32_t frequencyDeciHz = VFRTest_ScaleFloat(s_vfrConfig.frequency_hz, 10.0f);
  uint32_t frequencyMagnitude = VFRTest_GetMagnitude(frequencyDeciHz);

  if (s_readyNoticePending != 0U)
  {
    length = snprintf(s_noticeBuffer,
                      sizeof(s_noticeBuffer),
                      "VFR ready: Button1, PWM=A, ADC=CH1, fs=%luHz, f=%lu.%01luHz\r\n",
                      (unsigned long)VFRTest_ScaleFloat(s_vfrConfig.sample_rate_hz, 1.0f),
                      (unsigned long)(frequencyMagnitude / 10U),
                      (unsigned long)(frequencyMagnitude % 10U));
    if ((length > 0) && ((size_t)length < sizeof(s_noticeBuffer)) &&
        (VFRTest_TryWrite(s_noticeBuffer) != 0U))
    {
      s_readyNoticePending = 0U;
    }
  }
  if (s_startNoticePending != 0U)
  {
    length = snprintf(s_noticeBuffer,
                      sizeof(s_noticeBuffer),
                      "VFR start: f=%lu.%01luHz, warmup=%lucy, measure=%lucy, duty=0.4..0.6\r\n",
                      (unsigned long)(frequencyMagnitude / 10U),
                      (unsigned long)(frequencyMagnitude % 10U),
                      (unsigned long)s_vfrConfig.warmup_cycles,
                      (unsigned long)s_vfrConfig.measure_cycles);
    if ((length > 0) && ((size_t)length < sizeof(s_noticeBuffer)) &&
        (VFRTest_TryWrite(s_noticeBuffer) != 0U))
    {
      s_startNoticePending = 0U;
    }
  }
}

static void VFRTest_ServiceTerminalReport(void)
{
  int length;

  if (s_testState == VFR_TEST_STATE_COMPLETE_PENDING)
  {
    VFR_SinglePointResult result;
    VFR_SinglePointStatus status;
    float minDuty = s_minSuggestedDuty;
    float maxDuty = s_maxSuggestedDuty;
    uint8_t passed;

    status = VFR_SinglePointGetResult(&s_vfrHandle, &result);
    passed = ((status == VFR_SINGLE_POINT_OK) &&
              isfinite(result.voltage_amplitude) &&
              isfinite(result.gain_linear) &&
              isfinite(result.gain_db) &&
              isfinite(result.phase_deg) &&
              (result.voltage_amplitude > 0.0f) &&
              (minDuty >= (VFR_TEST_DUTY_MIN - VFR_TEST_DUTY_TOLERANCE)) &&
              (maxDuty <= (VFR_TEST_DUTY_MAX + VFR_TEST_DUTY_TOLERANCE)) &&
              (s_pwmEnabled == 0U)) ? 1U : 0U;

    if (s_displayRunFinished == 0U)
    {
      s_displayResult = result;
      s_displayResultAvailable =
        (((status == VFR_SINGLE_POINT_OK) ||
          (status == VFR_SINGLE_POINT_OK_WITH_GAIN_FLOOR)) &&
         isfinite(result.gain_db) && isfinite(result.phase_deg)) ? 1U : 0U;
      s_displayRunPassed = passed;
      s_displayRunFinished = 1U;
      s_displayRefreshRequested = 1U;
    }

    length = snprintf(s_reportBuffer,
                      sizeof(s_reportBuffer),
                      "VFR %s status=%s amp_mV=%ld gain_milli=%ld gain_db_milli=%ld "
                      "phase_mdeg=%ld warmup=%lu measure=%lu total=%lu "
                      "duty_min_ppm=%ld duty_max_ppm=%ld pwm=off\r\n",
                      (passed != 0U) ? "PASS" : "FAIL",
                      VFR_SinglePointStatusToString(status),
                      (long)VFRTest_ScaleFloat(result.voltage_amplitude, 1000.0f),
                      (long)VFRTest_ScaleFloat(result.gain_linear, 1000.0f),
                      (long)VFRTest_ScaleFloat(result.gain_db, 1000.0f),
                      (long)VFRTest_ScaleFloat(result.phase_deg, 1000.0f),
                      (unsigned long)result.warmup_samples,
                      (unsigned long)result.measure_samples,
                      (unsigned long)result.total_samples,
                      (long)VFRTest_ScaleFloat(minDuty, 1000000.0f),
                      (long)VFRTest_ScaleFloat(maxDuty, 1000000.0f));

    if ((length > 0) && ((size_t)length < sizeof(s_reportBuffer)) &&
        (VFRTest_TryWrite(s_reportBuffer) != 0U))
    {
      s_testState = VFR_TEST_STATE_IDLE;
    }
  }
  else if (s_testState == VFR_TEST_STATE_FAULT_PENDING)
  {
    VFR_SinglePointStatus status = s_terminalStatus;

    length = snprintf(s_reportBuffer,
                      sizeof(s_reportBuffer),
                      "VFR FAIL status=%s duty_min_ppm=%ld "
                      "duty_max_ppm=%ld pwm=off reset_required=1\r\n",
                      VFR_SinglePointStatusToString(status),
                      (long)VFRTest_ScaleFloat(s_minSuggestedDuty, 1000000.0f),
                      (long)VFRTest_ScaleFloat(s_maxSuggestedDuty, 1000000.0f));

    if ((length > 0) && ((size_t)length < sizeof(s_reportBuffer)) &&
        (VFRTest_TryWrite(s_reportBuffer) != 0U))
    {
      s_testState = VFR_TEST_STATE_FAULT_LATCHED;
    }
  }
}

void Scheduler_Button1Callback(void)
{
  if (s_testState == VFR_TEST_STATE_IDLE)
  {
    s_startRequested = 1U;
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
  if (Sample_Init() != SAMPLE_OK)
  {
    Error_Handler();
  }
  if (PWM_Init(PWM_TIMERA) != HAL_OK)
  {
    Error_Handler();
  }
  if (OLEDGFX_Init() == OLEDGFX_OK)
  {
    s_oledAvailable = 1U;
  }

  PWM_SetDutyCycle(PWM_TIMERA, VFR_TEST_MODULATION_BIAS);
  PWM_Stop(PWM_TIMERA);
  Scheduler_Init();

  while (1)
  {
    VFRTest_ServiceSerialErrors();
    VFRTest_ServiceNotices();

    if ((s_startRequested != 0U) && (s_testState == VFR_TEST_STATE_IDLE))
    {
      s_startRequested = 0U;
      VFRTest_Begin();
    }

    VFRTest_ServiceTerminalReport();
    VFRTest_ServiceDisplay();
  }
}

void App_HRTIM_RepetitionEventCallback(void)
{
  VFR_TestState state = s_testState;
  float actualVoltage;

  if ((state != VFR_TEST_STATE_ARMED) && (state != VFR_TEST_STATE_RUNNING))
  {
    return;
  }

  actualVoltage = Sample_GetTheoreticalVoltage(Sample_CH1);

  if (state == VFR_TEST_STATE_ARMED)
  {
    if (!isfinite(actualVoltage))
    {
      VFRTest_StopFromInterrupt(VFR_TEST_STATE_FAULT_PENDING,
                                VFR_SINGLE_POINT_NUMERIC_ERROR);
      return;
    }
    if (fabsf(actualVoltage) > VFR_TEST_VOLTAGE_ABS_LIMIT)
    {
      VFRTest_StopFromInterrupt(VFR_TEST_STATE_FAULT_PENDING,
                                VFR_SINGLE_POINT_VOLTAGE_LIMIT_EXCEEDED);
      return;
    }

  }

  {
    VFR_SinglePointOutput output;
    VFR_SinglePointState measurementState;

    measurementState = VFR_SinglePointTick(&s_vfrHandle, actualVoltage, &output);
    if ((measurementState == VFR_SINGLE_POINT_WARMUP) ||
        (measurementState == VFR_SINGLE_POINT_MEASURING))
    {
      if (output.pwm_state != VOLOOP_PWM_ENABLE)
      {
        VFRTest_StopFromInterrupt(VFR_TEST_STATE_FAULT_PENDING,
                                  VFR_SINGLE_POINT_INVALID_STATE);
        return;
      }
      if (!isfinite(output.modulation))
      {
        VFRTest_StopFromInterrupt(VFR_TEST_STATE_FAULT_PENDING,
                                  VFR_SINGLE_POINT_NUMERIC_ERROR);
        return;
      }
      if ((output.modulation < (VFR_TEST_DUTY_MIN - VFR_TEST_DUTY_TOLERANCE)) ||
          (output.modulation > (VFR_TEST_DUTY_MAX + VFR_TEST_DUTY_TOLERANCE)))
      {
        VFRTest_StopFromInterrupt(VFR_TEST_STATE_FAULT_PENDING,
                                  VFR_SINGLE_POINT_INVALID_STATE);
        return;
      }

      VFRTest_UpdateDuty(output.modulation);
      s_displayMeasurementState = measurementState;
      s_displayMeasurementIndex = (measurementState == VFR_SINGLE_POINT_WARMUP)
                                    ? s_vfrHandle.warmup_index
                                    : s_vfrHandle.measure_index;
      s_testState = VFR_TEST_STATE_RUNNING;
      return;
    }

    if (measurementState == VFR_SINGLE_POINT_COMPLETE)
    {
      VFRTest_StopFromInterrupt(VFR_TEST_STATE_COMPLETE_PENDING,
                                VFR_SinglePointGetStatus(&s_vfrHandle));
      return;
    }

    VFRTest_StopFromInterrupt(VFR_TEST_STATE_FAULT_PENDING,
                              VFR_SinglePointGetStatus(&s_vfrHandle));
  }
}
