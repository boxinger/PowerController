#include "multi_freq.h"

#include <limits.h>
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
#include "vfr_multi_point.h"

/* Avoid inheriting the weak callback attributes from scheduler.h here. */
void Scheduler_Init(void);

#define MULTIFREQ_SAMPLE_RATE_HZ (50000.0f)
#define MULTIFREQ_MODULATION_BIAS (0.5f)
#define MULTIFREQ_MODULATION_AMPLITUDE (0.1f)
#define MULTIFREQ_MIN_SAMPLES_PER_CYCLE (10U)
#define MULTIFREQ_MAX_SAMPLES_PER_POINT (100000U)
#define MULTIFREQ_VOLTAGE_ABS_LIMIT (50.0f)
#define MULTIFREQ_GAIN_FLOOR (1.0e-12f)

#define MULTIFREQ_DUTY_MIN (MULTIFREQ_MODULATION_BIAS - MULTIFREQ_MODULATION_AMPLITUDE)
#define MULTIFREQ_DUTY_MAX (MULTIFREQ_MODULATION_BIAS + MULTIFREQ_MODULATION_AMPLITUDE)
#define MULTIFREQ_DUTY_TOLERANCE (0.0001f)
#define MULTIFREQ_DISPLAY_PERIOD_MS (200U)
#define MULTIFREQ_DISPLAY_BUFFER_SIZE (24U)
#define MULTIFREQ_REPORT_BUFFER_SIZE (320U)
#define MULTIFREQ_RAD_TO_DEG (57.29577951308232f)

typedef enum {
  MULTIFREQ_APP_IDLE = 0U,
  MULTIFREQ_APP_ACTIVE,
  MULTIFREQ_APP_COMPLETE_PENDING,
  MULTIFREQ_APP_FAULT_PENDING,
  MULTIFREQ_APP_FAULT_LATCHED
} MultiFreq_AppState;

typedef enum {
  MULTIFREQ_OUTCOME_NONE = 0U,
  MULTIFREQ_OUTCOME_PASS,
  MULTIFREQ_OUTCOME_PARTIAL,
  MULTIFREQ_OUTCOME_FAIL
} MultiFreq_Outcome;

typedef enum {
  MULTIFREQ_CSV_IDLE = 0U,
  MULTIFREQ_CSV_HEADER,
  MULTIFREQ_CSV_POINTS,
  MULTIFREQ_CSV_FINISH
} MultiFreq_CsvState;

typedef struct {
  float amplitude;
  float gain_linear;
  float gain_db;
  float phase_deg;
  uint8_t valid;
} MultiFreq_DerivedResult;

static const float s_frequenciesHz[] = {
#include "frequencies.txt"
};

enum {
  MULTIFREQ_FREQUENCY_COUNT = sizeof(s_frequenciesHz) / sizeof(s_frequenciesHz[0])
};

static VFR_MultiPointResult s_results[MULTIFREQ_FREQUENCY_COUNT];

static const VFR_MultiPointConfig s_multiConfig = {
  .sample_rate_hz = MULTIFREQ_SAMPLE_RATE_HZ,
  .modulation_bias = MULTIFREQ_MODULATION_BIAS,
  .modulation_amplitude = MULTIFREQ_MODULATION_AMPLITUDE,
  .min_samples_per_cycle = MULTIFREQ_MIN_SAMPLES_PER_CYCLE,
  .max_samples_per_point = MULTIFREQ_MAX_SAMPLES_PER_POINT,
  .voltage_abs_limit = MULTIFREQ_VOLTAGE_ABS_LIMIT,
  .gain_floor = MULTIFREQ_GAIN_FLOOR,
  .frequencies_hz = s_frequenciesHz,
  .frequency_count = MULTIFREQ_FREQUENCY_COUNT,
  .results = s_results,
  .result_capacity = MULTIFREQ_FREQUENCY_COUNT,
};

static VFR_MultiPointHandle s_multiHandle;
static volatile MultiFreq_AppState s_appState = MULTIFREQ_APP_IDLE;
static volatile VFR_MultiPointStatus s_terminalStatus = VFR_MULTI_POINT_OK;
static volatile VFR_MultiPointState s_displayScanState = VFR_MULTI_POINT_RESET;
static volatile uint32_t s_displayCurrentIndex = 0U;
static volatile uint32_t s_displayStageIndex = 0U;
static volatile uint32_t s_displayStageSamples = 0U;
static volatile uint32_t s_processedCount = 0U;
static volatile int32_t s_latestSuccessfulIndex = -1;
static volatile uint8_t s_startRequested = 0U;
static volatile uint8_t s_csvResendRequested = 0U;
static volatile uint8_t s_csvAvailable = 0U;
static volatile uint8_t s_pwmEnabled = 0U;
static volatile uint8_t s_displayRefreshRequested = 1U;
static volatile MultiFreq_Outcome s_displayOutcome = MULTIFREQ_OUTCOME_NONE;
static volatile uint32_t s_browseIndex = 0U;
static volatile float s_minSuggestedDuty = MULTIFREQ_MODULATION_BIAS;
static volatile float s_maxSuggestedDuty = MULTIFREQ_MODULATION_BIAS;

static uint8_t s_oledAvailable = 0U;
static MultiFreq_CsvState s_csvState = MULTIFREQ_CSV_IDLE;
static uint32_t s_csvPointIndex = 0U;
static uint8_t s_csvResendActive = 0U;
static uint32_t s_lastDisplayTick = 0U;
static char s_reportBuffer[MULTIFREQ_REPORT_BUFFER_SIZE];

static uint8_t MultiFreq_ApplyOutput(VFR_MultiPointState scanState,
                                     const VFR_MultiPointOutput *output);
static void MultiFreq_Begin(void);
static MultiFreq_DerivedResult MultiFreq_DeriveResult(const VFR_MultiPointResult *result);
static void MultiFreq_DrawDisplay(void);
static void MultiFreq_FormatFloat(char *buffer, size_t bufferSize, float value);
static uint32_t MultiFreq_GetMagnitude(int32_t value);
static uint64_t MultiFreq_GetMagnitude64(int64_t value);
static const char *MultiFreq_GetShortStatus(VFR_SinglePointStatus status);
static uint8_t MultiFreq_IsSuccessfulPoint(const VFR_MultiPointResult *result);
static int32_t MultiFreq_ScaleFloat(float value, float scale);
static int64_t MultiFreq_ScaleFloat64(float value, double scale);
static void MultiFreq_ServiceCsvOutput(void);
static void MultiFreq_ServiceDisplay(void);
static void MultiFreq_ServiceSerialErrors(void);
static void MultiFreq_StopFromInterrupt(MultiFreq_AppState terminalState,
                                        VFR_MultiPointStatus status);
static uint8_t MultiFreq_TryWrite(const char *text);

static uint8_t MultiFreq_TryWrite(const char *text)
{
  size_t length;

  if (text == NULL)
  {
    return 0U;
  }

  length = strlen(text);
  return (serial_stream_try_write((const uint8_t *)text, length) == SERIAL_STATUS_OK) ? 1U : 0U;
}

static int32_t MultiFreq_ScaleFloat(float value, float scale)
{
  double scaled;

  if (!isfinite(value) || !isfinite(scale))
  {
    return 0;
  }

  scaled = round((double)value * (double)scale);
  if (scaled > (double)INT32_MAX)
  {
    return INT32_MAX;
  }
  if (scaled < (double)INT32_MIN)
  {
    return INT32_MIN;
  }

  return (int32_t)scaled;
}

static int64_t MultiFreq_ScaleFloat64(float value, double scale)
{
  double scaled;

  if (!isfinite(value) || !isfinite(scale))
  {
    return 0;
  }

  scaled = round((double)value * scale);
  if (scaled >= (double)INT64_MAX)
  {
    return INT64_MAX;
  }
  if (scaled <= (double)INT64_MIN)
  {
    return INT64_MIN;
  }

  return (int64_t)scaled;
}

static uint32_t MultiFreq_GetMagnitude(int32_t value)
{
  if (value < 0)
  {
    return (uint32_t)(-(value + 1)) + 1U;
  }

  return (uint32_t)value;
}

static uint64_t MultiFreq_GetMagnitude64(int64_t value)
{
  if (value < 0)
  {
    return (uint64_t)(-(value + 1)) + 1ULL;
  }

  return (uint64_t)value;
}

static void MultiFreq_FormatFloat(char *buffer, size_t bufferSize, float value)
{
  int64_t scaled;
  uint64_t magnitude;

  if ((buffer == NULL) || (bufferSize == 0U))
  {
    return;
  }
  if (!isfinite(value))
  {
    (void)snprintf(buffer, bufferSize, "nan");
    return;
  }

  scaled = MultiFreq_ScaleFloat64(value, 1000000.0);
  magnitude = MultiFreq_GetMagnitude64(scaled);
  (void)snprintf(buffer,
                 bufferSize,
                 "%s%lu.%06lu",
                 (scaled < 0) ? "-" : "",
                 (unsigned long)(magnitude / 1000000ULL),
                 (unsigned long)(magnitude % 1000000ULL));
}

static uint8_t MultiFreq_IsSuccessfulPoint(const VFR_MultiPointResult *result)
{
  if (result == NULL)
  {
    return 0U;
  }

  return ((result->status == VFR_SINGLE_POINT_OK) ||
          (result->status == VFR_SINGLE_POINT_OK_WITH_GAIN_FLOOR)) ? 1U : 0U;
}

static MultiFreq_DerivedResult MultiFreq_DeriveResult(const VFR_MultiPointResult *result)
{
  MultiFreq_DerivedResult derived = { 0 };

  if ((MultiFreq_IsSuccessfulPoint(result) == 0U) ||
      !isfinite(result->synchronous_component) ||
      !isfinite(result->quadrature_component))
  {
    return derived;
  }

  derived.amplitude = hypotf(result->synchronous_component, result->quadrature_component);
  derived.gain_linear = derived.amplitude / MULTIFREQ_MODULATION_AMPLITUDE;
  if (derived.gain_linear < MULTIFREQ_GAIN_FLOOR)
  {
    derived.gain_linear = MULTIFREQ_GAIN_FLOOR;
  }
  derived.gain_db = 20.0f * log10f(derived.gain_linear);
  derived.phase_deg = atan2f(result->quadrature_component,
                             result->synchronous_component) * MULTIFREQ_RAD_TO_DEG;
  if (derived.phase_deg >= 180.0f)
  {
    derived.phase_deg -= 360.0f;
  }

  if (!isfinite(derived.amplitude) || !isfinite(derived.gain_linear) ||
      !isfinite(derived.gain_db) || !isfinite(derived.phase_deg))
  {
    return (MultiFreq_DerivedResult){ 0 };
  }

  derived.valid = 1U;
  return derived;
}

static const char *MultiFreq_GetShortStatus(VFR_SinglePointStatus status)
{
  switch (status)
  {
    case VFR_SINGLE_POINT_OK:
      return "OK";
    case VFR_SINGLE_POINT_OK_WITH_GAIN_FLOOR:
      return "GAIN FLOOR";
    case VFR_SINGLE_POINT_INVALID_FREQUENCY:
      return "BAD FREQ";
    case VFR_SINGLE_POINT_INSUFFICIENT_SAMPLES:
      return "FEW SAMPLE";
    case VFR_SINGLE_POINT_SAMPLE_LIMIT_EXCEEDED:
      return "SAMPLE LIM";
    case VFR_SINGLE_POINT_VOLTAGE_LIMIT_EXCEEDED:
      return "VOLT LIMIT";
    case VFR_SINGLE_POINT_NUMERIC_ERROR:
      return "NUMERIC";
    case VFR_SINGLE_POINT_INVALID_ARGUMENT:
      return "BAD ARG";
    case VFR_SINGLE_POINT_INVALID_STATE:
      return "BAD STATE";
    default:
      return "UNKNOWN";
  }
}

static void MultiFreq_StopFromInterrupt(MultiFreq_AppState terminalState,
                                        VFR_MultiPointStatus status)
{
  PWM_Stop(PWM_TIMERA);
  s_pwmEnabled = 0U;
  s_terminalStatus = status;
  s_displayRefreshRequested = 1U;
  __DMB();
  s_appState = terminalState;
}

static uint8_t MultiFreq_ApplyOutput(VFR_MultiPointState scanState,
                                     const VFR_MultiPointOutput *output)
{
  if (output->pwm_state == VOLOOP_PWM_ENABLE)
  {
    if (((scanState != VFR_MULTI_POINT_WARMUP) &&
         (scanState != VFR_MULTI_POINT_MEASURING)) ||
        !isfinite(output->modulation) ||
        (output->modulation < (MULTIFREQ_DUTY_MIN - MULTIFREQ_DUTY_TOLERANCE)) ||
        (output->modulation > (MULTIFREQ_DUTY_MAX + MULTIFREQ_DUTY_TOLERANCE)))
    {
      return 0U;
    }

    if (output->modulation < s_minSuggestedDuty)
    {
      s_minSuggestedDuty = output->modulation;
    }
    if (output->modulation > s_maxSuggestedDuty)
    {
      s_maxSuggestedDuty = output->modulation;
    }

    PWM_SetDutyCycle(PWM_TIMERA, output->modulation);
    if (s_pwmEnabled == 0U)
    {
      PWM_Start(PWM_TIMERA);
      s_pwmEnabled = 1U;
    }
    return 1U;
  }

  if (output->pwm_state != VOLOOP_PWM_DISABLED)
  {
    return 0U;
  }

  PWM_Stop(PWM_TIMERA);
  s_pwmEnabled = 0U;
  return ((scanState == VFR_MULTI_POINT_BETWEEN_POINTS) ||
          (scanState == VFR_MULTI_POINT_COMPLETE) ||
          (scanState == VFR_MULTI_POINT_ERROR)) ? 1U : 0U;
}

static void MultiFreq_Begin(void)
{
  VFR_MultiPointStatus status;
  uint32_t primask;

  status = VFR_MultiPointInit(&s_multiHandle, &s_multiConfig);
  if (status != VFR_MULTI_POINT_OK)
  {
    s_terminalStatus = status;
    s_displayRefreshRequested = 1U;
    s_appState = MULTIFREQ_APP_FAULT_PENDING;
    return;
  }

  s_terminalStatus = VFR_MULTI_POINT_OK;
  s_displayScanState = VFR_MULTI_POINT_READY;
  s_displayCurrentIndex = 0U;
  s_displayStageIndex = 0U;
  s_displayStageSamples = 0U;
  s_processedCount = 0U;
  s_latestSuccessfulIndex = -1;
  s_displayOutcome = MULTIFREQ_OUTCOME_NONE;
  s_browseIndex = 0U;
  s_csvState = MULTIFREQ_CSV_IDLE;
  s_csvPointIndex = 0U;
  s_csvResendRequested = 0U;
  s_csvAvailable = 0U;
  s_csvResendActive = 0U;
  s_minSuggestedDuty = MULTIFREQ_MODULATION_BIAS;
  s_maxSuggestedDuty = MULTIFREQ_MODULATION_BIAS;

  PWM_SetDutyCycle(PWM_TIMERA, MULTIFREQ_MODULATION_BIAS);
  PWM_Stop(PWM_TIMERA);
  s_pwmEnabled = 0U;

  primask = __get_PRIMASK();
  __disable_irq();
  __DMB();
  s_appState = MULTIFREQ_APP_ACTIVE;
  if (primask == 0U)
  {
    __enable_irq();
  }

  s_displayRefreshRequested = 1U;
}

static void MultiFreq_DrawFrequency(char *line, size_t lineSize, float frequencyHz)
{
  int32_t deciHz = MultiFreq_ScaleFloat(frequencyHz, 10.0f);
  uint32_t magnitude = MultiFreq_GetMagnitude(deciHz);

  (void)snprintf(line,
                 lineSize,
                 "F:%c%lu.%01luHz",
                 (deciHz < 0) ? '-' : ' ',
                 (unsigned long)(magnitude / 10U),
                 (unsigned long)(magnitude % 10U));
}

static void MultiFreq_DrawResult(const VFR_MultiPointResult *result)
{
  char line[MULTIFREQ_DISPLAY_BUFFER_SIZE];
  MultiFreq_DerivedResult derived = MultiFreq_DeriveResult(result);

  if (derived.valid != 0U)
  {
    int32_t gainCentiDb = MultiFreq_ScaleFloat(derived.gain_db, 100.0f);
    int32_t phaseDeciDeg = MultiFreq_ScaleFloat(derived.phase_deg, 10.0f);
    uint32_t gainMagnitude = MultiFreq_GetMagnitude(gainCentiDb);
    uint32_t phaseMagnitude = MultiFreq_GetMagnitude(phaseDeciDeg);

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
  else if ((result != NULL) &&
           (result->status != VFR_SINGLE_POINT_INVALID_STATE))
  {
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, "G:SKIPPED", OLEDGFX_Clip);
    (void)snprintf(line, sizeof(line), "E:%s", MultiFreq_GetShortStatus(result->status));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, line, OLEDGFX_Clip);
  }
  else
  {
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, "G:-- dB", OLEDGFX_Clip);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, "P:-- deg", OLEDGFX_Clip);
  }
}

static void MultiFreq_DrawDisplay(void)
{
  char line[MULTIFREQ_DISPLAY_BUFFER_SIZE];
  MultiFreq_AppState appState = s_appState;
  VFR_MultiPointState scanState = s_displayScanState;
  uint32_t currentIndex = s_displayCurrentIndex;
  uint32_t stageIndex = s_displayStageIndex;
  uint32_t stageSamples = s_displayStageSamples;
  uint32_t processed = s_processedCount;
  MultiFreq_Outcome outcome = s_displayOutcome;
  uint32_t resultIndex = s_browseIndex;
  uint32_t progress = 0U;
  const VFR_MultiPointResult *displayResult = NULL;

  (void)OLEDGFX_Clear();

  if ((appState == MULTIFREQ_APP_FAULT_PENDING) ||
      (appState == MULTIFREQ_APP_FAULT_LATCHED))
  {
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, "S:FAULT", OLEDGFX_Clip);
    (void)snprintf(line,
                   sizeof(line),
                   "POINT:%lu/%lu",
                   (unsigned long)processed,
                   (unsigned long)MULTIFREQ_FREQUENCY_COUNT);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, "PWM:OFF", OLEDGFX_Clip);
    (void)snprintf(line,
                   sizeof(line),
                   "E:%s",
                   VFR_MultiPointStatusToString(s_terminalStatus));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, line, OLEDGFX_Clip);
    (void)OLEDGFX_Submit();
    return;
  }

  if (appState == MULTIFREQ_APP_ACTIVE)
  {
    if (currentIndex >= MULTIFREQ_FREQUENCY_COUNT)
    {
      currentIndex = MULTIFREQ_FREQUENCY_COUNT - 1U;
    }

    if (stageSamples > 0U)
    {
      progress = (uint32_t)(((uint64_t)stageIndex * 100U) / stageSamples);
      if (progress > 100U)
      {
        progress = 100U;
      }
    }

    if (scanState == VFR_MULTI_POINT_MEASURING)
    {
      (void)snprintf(line,
                     sizeof(line),
                     "S:MEAS %lu/%lu %lu%%",
                     (unsigned long)(currentIndex + 1U),
                     (unsigned long)MULTIFREQ_FREQUENCY_COUNT,
                     (unsigned long)progress);
    }
    else if (scanState == VFR_MULTI_POINT_WARMUP)
    {
      (void)snprintf(line,
                     sizeof(line),
                     "S:WARM %lu/%lu %lu%%",
                     (unsigned long)(currentIndex + 1U),
                     (unsigned long)MULTIFREQ_FREQUENCY_COUNT,
                     (unsigned long)progress);
    }
    else
    {
      (void)snprintf(line,
                     sizeof(line),
                     "S:NEXT %lu/%lu",
                     (unsigned long)(currentIndex + 1U),
                     (unsigned long)MULTIFREQ_FREQUENCY_COUNT);
    }
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, line, OLEDGFX_Clip);

    MultiFreq_DrawFrequency(line, sizeof(line), s_frequenciesHz[currentIndex]);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);

    if ((s_latestSuccessfulIndex >= 0) &&
        ((uint32_t)s_latestSuccessfulIndex < MULTIFREQ_FREQUENCY_COUNT))
    {
      displayResult = &s_results[(uint32_t)s_latestSuccessfulIndex];
    }
    MultiFreq_DrawResult(displayResult);
  }
  else if ((outcome != MULTIFREQ_OUTCOME_NONE) ||
           (appState == MULTIFREQ_APP_COMPLETE_PENDING))
  {
    if (resultIndex >= MULTIFREQ_FREQUENCY_COUNT)
    {
      resultIndex = MULTIFREQ_FREQUENCY_COUNT - 1U;
    }

    if (outcome == MULTIFREQ_OUTCOME_PASS)
    {
      (void)snprintf(line, sizeof(line), "S:PASS %lu/%lu",
                     (unsigned long)(resultIndex + 1U),
                     (unsigned long)MULTIFREQ_FREQUENCY_COUNT);
    }
    else if (outcome == MULTIFREQ_OUTCOME_PARTIAL)
    {
      (void)snprintf(line, sizeof(line), "S:PART %lu/%lu",
                     (unsigned long)(resultIndex + 1U),
                     (unsigned long)MULTIFREQ_FREQUENCY_COUNT);
    }
    else if (outcome == MULTIFREQ_OUTCOME_FAIL)
    {
      (void)snprintf(line, sizeof(line), "S:FAIL %lu/%lu",
                     (unsigned long)(resultIndex + 1U),
                     (unsigned long)MULTIFREQ_FREQUENCY_COUNT);
    }
    else
    {
      (void)snprintf(line, sizeof(line), "S:DONE %lu/%lu",
                     (unsigned long)(resultIndex + 1U),
                     (unsigned long)MULTIFREQ_FREQUENCY_COUNT);
    }
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, line, OLEDGFX_Clip);
    MultiFreq_DrawFrequency(line, sizeof(line), s_results[resultIndex].frequency_hz);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);
    MultiFreq_DrawResult(&s_results[resultIndex]);
  }
  else
  {
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, "S:READY B1 START", OLEDGFX_Clip);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, "F:5..5000Hz 61PT", OLEDGFX_Clip);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, "G:-- dB", OLEDGFX_Clip);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, "P:-- deg", OLEDGFX_Clip);
  }

  (void)OLEDGFX_Submit();
}

static void MultiFreq_ServiceDisplay(void)
{
  uint32_t now;

  if (s_oledAvailable == 0U)
  {
    return;
  }

  now = HAL_GetTick();
  if ((s_displayRefreshRequested == 0U) &&
      ((now - s_lastDisplayTick) < MULTIFREQ_DISPLAY_PERIOD_MS))
  {
    return;
  }

  s_displayRefreshRequested = 0U;
  s_lastDisplayTick = now;
  MultiFreq_DrawDisplay();
}

static void MultiFreq_ServiceSerialErrors(void)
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

static void MultiFreq_ServiceCsvOutput(void)
{
  MultiFreq_AppState appState = s_appState;
  uint32_t processed = s_processedCount;
  uint8_t terminalOutput = ((appState == MULTIFREQ_APP_COMPLETE_PENDING) ||
                            (appState == MULTIFREQ_APP_FAULT_PENDING)) ? 1U : 0U;
  int length;

  if (terminalOutput == 0U)
  {
    if (s_csvResendActive == 0U)
    {
      if ((s_csvResendRequested == 0U) || (s_csvAvailable == 0U))
      {
        return;
      }

      s_csvResendRequested = 0U;
      s_csvPointIndex = 0U;
      s_csvState = MULTIFREQ_CSV_HEADER;
      s_csvResendActive = 1U;
    }
  }
  else if (s_csvState == MULTIFREQ_CSV_IDLE)
  {
    s_csvPointIndex = 0U;
    s_csvState = MULTIFREQ_CSV_HEADER;
  }

  if (s_csvState == MULTIFREQ_CSV_HEADER)
  {
    length = snprintf(s_reportBuffer,
                      sizeof(s_reportBuffer),
                      "frequency_hz,synchronous_component,quadrature_component,status\r\n");
    if ((length > 0) && ((size_t)length < sizeof(s_reportBuffer)) &&
        (MultiFreq_TryWrite(s_reportBuffer) != 0U))
    {
      s_csvState = MULTIFREQ_CSV_POINTS;
    }
    return;
  }

  if (s_csvState == MULTIFREQ_CSV_POINTS)
  {
    const VFR_MultiPointResult *result;
    char frequencyText[24];
    char synchronousText[24];
    char quadratureText[24];

    if (s_csvPointIndex >= MULTIFREQ_FREQUENCY_COUNT)
    {
      s_csvState = MULTIFREQ_CSV_FINISH;
      return;
    }

    result = &s_results[s_csvPointIndex];
    MultiFreq_FormatFloat(frequencyText, sizeof(frequencyText), result->frequency_hz);
    MultiFreq_FormatFloat(synchronousText,
                          sizeof(synchronousText),
                          result->synchronous_component);
    MultiFreq_FormatFloat(quadratureText,
                          sizeof(quadratureText),
                          result->quadrature_component);

    length = snprintf(s_reportBuffer,
                      sizeof(s_reportBuffer),
                      "%s,%s,%s,%u\r\n",
                      frequencyText,
                      synchronousText,
                      quadratureText,
                      (unsigned int)result->status);
    if ((length > 0) && ((size_t)length < sizeof(s_reportBuffer)) &&
        (MultiFreq_TryWrite(s_reportBuffer) != 0U))
    {
      ++s_csvPointIndex;
    }
    return;
  }

  if (s_csvState == MULTIFREQ_CSV_FINISH)
  {
    VFR_MultiPointStatus status = s_terminalStatus;
    uint32_t successful = VFR_MultiPointGetSuccessfulCount(&s_multiHandle);
    uint32_t skipped = VFR_MultiPointGetSkippedCount(&s_multiHandle);
    MultiFreq_Outcome outcome = MULTIFREQ_OUTCOME_FAIL;

    if (s_csvResendActive != 0U)
    {
      s_csvResendActive = 0U;
      s_csvState = MULTIFREQ_CSV_IDLE;
      return;
    }

    if (appState == MULTIFREQ_APP_COMPLETE_PENDING)
    {
      uint8_t allResultsValid = 1U;
      uint8_t passed;
      uint32_t index;

      for (index = 0U; index < MULTIFREQ_FREQUENCY_COUNT; ++index)
      {
        if ((MultiFreq_IsSuccessfulPoint(&s_results[index]) != 0U) &&
            (MultiFreq_DeriveResult(&s_results[index]).valid == 0U))
        {
          allResultsValid = 0U;
        }
      }

      passed = ((status == VFR_MULTI_POINT_OK) &&
                (processed == MULTIFREQ_FREQUENCY_COUNT) &&
                (successful == MULTIFREQ_FREQUENCY_COUNT) &&
                (skipped == 0U) &&
                (allResultsValid != 0U) &&
                (s_minSuggestedDuty >= (MULTIFREQ_DUTY_MIN - MULTIFREQ_DUTY_TOLERANCE)) &&
                (s_maxSuggestedDuty <= (MULTIFREQ_DUTY_MAX + MULTIFREQ_DUTY_TOLERANCE)) &&
                (s_pwmEnabled == 0U)) ? 1U : 0U;

      if (passed != 0U)
      {
        outcome = MULTIFREQ_OUTCOME_PASS;
      }
      else if ((status == VFR_MULTI_POINT_OK_WITH_SKIPPED_POINTS) &&
               (processed == MULTIFREQ_FREQUENCY_COUNT) &&
               (skipped > 0U) && (allResultsValid != 0U) &&
               (s_pwmEnabled == 0U))
      {
        outcome = MULTIFREQ_OUTCOME_PARTIAL;
      }
    }

    s_csvState = MULTIFREQ_CSV_IDLE;
    s_csvAvailable = 1U;
    s_displayRefreshRequested = 1U;
    if (appState == MULTIFREQ_APP_COMPLETE_PENDING)
    {
      s_browseIndex = MULTIFREQ_FREQUENCY_COUNT - 1U;
      s_displayOutcome = outcome;
      __DMB();
      s_appState = MULTIFREQ_APP_IDLE;
    }
    else
    {
      s_appState = MULTIFREQ_APP_FAULT_LATCHED;
    }
  }
}

void Scheduler_Button1Callback(void)
{
  if (s_appState == MULTIFREQ_APP_IDLE)
  {
    s_startRequested = 1U;
  }
}

void Scheduler_Button2Callback(void)
{
  if ((s_appState == MULTIFREQ_APP_IDLE) &&
      (s_displayOutcome != MULTIFREQ_OUTCOME_NONE))
  {
    s_browseIndex = (s_browseIndex == 0U) ?
                      (MULTIFREQ_FREQUENCY_COUNT - 1U) :
                      (s_browseIndex - 1U);
    s_displayRefreshRequested = 1U;
  }
}

void Scheduler_Button3Callback(void)
{
  if ((s_appState == MULTIFREQ_APP_IDLE) &&
      (s_displayOutcome != MULTIFREQ_OUTCOME_NONE))
  {
    s_browseIndex = (s_browseIndex + 1U) % MULTIFREQ_FREQUENCY_COUNT;
    s_displayRefreshRequested = 1U;
  }
}

void Scheduler_Button4Callback(void)
{
  MultiFreq_AppState state = s_appState;

  if (((state == MULTIFREQ_APP_IDLE) ||
       (state == MULTIFREQ_APP_FAULT_LATCHED)) &&
      (s_csvAvailable != 0U))
  {
    s_csvResendRequested = 1U;
  }
}

void multifreq_run(void)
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

  PWM_SetDutyCycle(PWM_TIMERA, MULTIFREQ_MODULATION_BIAS);
  PWM_Stop(PWM_TIMERA);
  Scheduler_Init();

  while (1)
  {
    MultiFreq_ServiceSerialErrors();

    if ((s_startRequested != 0U) && (s_appState == MULTIFREQ_APP_IDLE))
    {
      s_startRequested = 0U;
      MultiFreq_Begin();
    }

    MultiFreq_ServiceCsvOutput();
    MultiFreq_ServiceDisplay();
  }
}

void App_HRTIM_RepetitionEventCallback(void)
{
  VFR_MultiPointOutput output;
  VFR_MultiPointState scanState;
  uint32_t processed;
  float actualVoltage;

  if (s_appState != MULTIFREQ_APP_ACTIVE)
  {
    return;
  }

  actualVoltage = Sample_GetTheoreticalVoltage(Sample_CH1);
  scanState = VFR_MultiPointTick(&s_multiHandle, actualVoltage, &output);

  s_displayScanState = scanState;
  s_displayCurrentIndex = s_multiHandle.current_index;
  if (scanState == VFR_MULTI_POINT_WARMUP)
  {
    s_displayStageIndex = s_multiHandle.point_handle.warmup_index;
    s_displayStageSamples = s_multiHandle.point_handle.warmup_samples;
  }
  else if (scanState == VFR_MULTI_POINT_MEASURING)
  {
    s_displayStageIndex = s_multiHandle.point_handle.measure_index;
    s_displayStageSamples = s_multiHandle.point_handle.measure_samples;
  }
  else
  {
    s_displayStageIndex = 0U;
    s_displayStageSamples = 0U;
  }

  processed = VFR_MultiPointGetProcessedCount(&s_multiHandle);
  if (processed > s_processedCount)
  {
    uint32_t completedIndex = processed - 1U;

    if ((completedIndex < MULTIFREQ_FREQUENCY_COUNT) &&
        (MultiFreq_IsSuccessfulPoint(&s_results[completedIndex]) != 0U))
    {
      s_latestSuccessfulIndex = (int32_t)completedIndex;
    }
    __DMB();
    s_processedCount = processed;
    s_displayRefreshRequested = 1U;
  }

  if (MultiFreq_ApplyOutput(scanState, &output) == 0U)
  {
    MultiFreq_StopFromInterrupt(MULTIFREQ_APP_FAULT_PENDING,
                                VFR_MULTI_POINT_INVALID_STATE);
    return;
  }

  if (scanState == VFR_MULTI_POINT_COMPLETE)
  {
    s_browseIndex = MULTIFREQ_FREQUENCY_COUNT - 1U;
    MultiFreq_StopFromInterrupt(MULTIFREQ_APP_COMPLETE_PENDING,
                                VFR_MultiPointGetStatus(&s_multiHandle));
  }
  else if (scanState == VFR_MULTI_POINT_ERROR)
  {
    MultiFreq_StopFromInterrupt(MULTIFREQ_APP_FAULT_PENDING,
                                VFR_MultiPointGetStatus(&s_multiHandle));
  }
}
