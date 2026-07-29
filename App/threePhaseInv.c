#include "threePhaseInv.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "PWM.h"
#include "encoder.h"
#include "main.h"
#include "oledgfx.h"
#include "sample.h"
#include "serial_stream.h"
#include "usart.h"
#include "voloop_3phOffInv.h"
#include "voloop_pid.h"

/*
 * Low-power bench defaults. The controller gains must be retuned for the
 * actual output filter, DC link, load, and sensing polarity before operation
 * on an unrestricted power source.
 */
#define THREEPHINV_CONTROL_FREQUENCY_HZ_U32       (10000U)
#define THREEPHINV_OUTPUT_FREQUENCY_HZ            (60.0f)
#define THREEPHINV_ALTERNATE_FREQUENCY_HZ         (30.0f)
#define THREEPHINV_INITIAL_PHASE_RAD              (0.0f)
#define THREEPHINV_TARGET_LINE_VOLTAGE_PEAK_V     (20.0f)
#define THREEPHINV_TARGET_LINE_VOLTAGE_MIN_V      (10.0f)
#define THREEPHINV_TARGET_LINE_VOLTAGE_MAX_V      (25.0f)
#define THREEPHINV_TARGET_LINE_VOLTAGE_STEP_V      (0.5f)

#define THREEPHINV_BUS_UNDERVOLTAGE_V              (5.0f)
#define THREEPHINV_BUS_OVERVOLTAGE_V               (60.0f)
#define THREEPHINV_LINE_OVERVOLTAGE_V              (60.0f)
#define THREEPHINV_PHASE_OVERCURRENT_A              (3.0f)

#define THREEPHINV_VOLTAGE_PI_GAIN                  (0.001f)
#define THREEPHINV_VOLTAGE_PI_ZERO_HZ              (20.0f)
#define THREEPHINV_CURRENT_PI_GAIN                  (0.05f)
#define THREEPHINV_CURRENT_PI_ZERO_HZ             (400.0f)

#define THREEPHINV_DISPLAY_PERIOD_MS              (200U)
#define THREEPHINV_DISPLAY_LINE_SIZE               (32U)
#define THREEPHINV_SERIAL_REPORT_SIZE             (512U)
#define THREEPHINV_VALUE_TENTHS_SCALE              (10.0f)
#define THREEPHINV_FREQUENCY_MILLIHZ_SCALE       (1000.0f)
#define THREEPHINV_DUTY_PPM_SCALE             (1000000.0f)

/* Avoid inheriting the weak callback attribute from scheduler.h here. */
void Scheduler_Init(void);

typedef enum
{
  THREEPHINV_APP_FAULT_NONE = 0U,
  THREEPHINV_APP_FAULT_SERIAL_INIT,
  THREEPHINV_APP_FAULT_SERIAL_START,
  THREEPHINV_APP_FAULT_OLED_INIT,
  THREEPHINV_APP_FAULT_SAMPLE_INIT,
  THREEPHINV_APP_FAULT_PWM_A_INIT,
  THREEPHINV_APP_FAULT_PWM_B_INIT,
  THREEPHINV_APP_FAULT_PWM_C_INIT,
  THREEPHINV_APP_FAULT_INVERTER_INIT,
  THREEPHINV_APP_FAULT_START,
  THREEPHINV_APP_FAULT_STOP,
  THREEPHINV_APP_FAULT_CLEAR,
  THREEPHINV_APP_FAULT_SYNC,
  THREEPHINV_APP_FAULT_INVERTER_STATE,
  THREEPHINV_APP_FAULT_INVALID_OUTPUT,
  THREEPHINV_APP_FAULT_SET_VALUE,
  THREEPHINV_APP_FAULT_SET_FREQUENCY
} ThreePhInv_AppFaultCode;

typedef enum
{
  THREEPHINV_EVENT_NONE = 0U,
  THREEPHINV_EVENT_INIT,
  THREEPHINV_EVENT_START,
  THREEPHINV_EVENT_STOP,
  THREEPHINV_EVENT_CLEAR,
  THREEPHINV_EVENT_SYNC,
  THREEPHINV_EVENT_STATE,
  THREEPHINV_EVENT_OUTPUT,
  THREEPHINV_EVENT_SET_VALUE,
  THREEPHINV_EVENT_SET_FREQUENCY
} ThreePhInv_FaultEvent;

typedef struct
{
  ThreePhOffInv_InputTypeDef input;
  ThreePhOffInv_OutputTypeDef output;
  uint16_t rawBusVoltage;
  uint16_t rawLineVoltageAB;
  uint16_t rawLineVoltageBC;
  uint16_t rawPhaseCurrentA;
  uint16_t rawPhaseCurrentB;
  ThreePhOffInv_StateTypeDef state;
  ThreePhOffInv_FaultCodeTypeDef inverterFault;
  NCO_StateTypeDef ncoState;
  VOLOOP_StatusTypeDef status;
  ThreePhInv_AppFaultCode appFault;
  ThreePhInv_FaultEvent event;
  float frequency;
  int32_t phaseQ31;
  uint8_t pwmEnabled;
} ThreePhInv_Snapshot;

static ThreePhOffInv_HandleTypeDef s_inverter;
static ThreePhInv_Snapshot s_liveSnapshot;
static ThreePhInv_Snapshot s_faultSnapshot;

static volatile ThreePhInv_AppFaultCode s_appFault =
  THREEPHINV_APP_FAULT_NONE;
static volatile uint8_t s_controlReady = 0U;
static volatile uint8_t s_startRequested = 0U;
static volatile uint8_t s_stopClearRequested = 0U;
static volatile uint8_t s_resendRequested = 0U;
static volatile uint8_t s_frequencyToggleRequested = 0U;
static volatile uint8_t s_reportPending = 0U;
static volatile uint8_t s_lastReportValid = 0U;
static volatile uint8_t s_displayRefreshRequested = 1U;
static volatile uint8_t s_pwmEnabled = 0U;

static uint8_t s_serialAvailable = 0U;
static uint8_t s_oledAvailable = 0U;
static volatile float s_targetLineVoltagePeak =
  THREEPHINV_TARGET_LINE_VOLTAGE_PEAK_V;
static volatile float s_targetOutputFrequency =
  THREEPHINV_OUTPUT_FREQUENCY_HZ;
static uint32_t s_lastDisplayTick = 0U;
static char s_serialReport[THREEPHINV_SERIAL_REPORT_SIZE];

static int32_t ThreePhInv_ScaleFloat(float value, float scale)
{
  float scaled;

  if (!isfinite(value))
  {
    return 0;
  }

  scaled = value * scale;
  if (scaled >= 0.0f)
  {
    return (int32_t)(scaled + 0.5f);
  }
  return (int32_t)(scaled - 0.5f);
}

static void ThreePhInv_FormatTenths(char *buffer, size_t size, float value)
{
  int32_t tenths = ThreePhInv_ScaleFloat(
    value, THREEPHINV_VALUE_TENTHS_SCALE);
  uint32_t magnitude;

  if (tenths < 0)
  {
    magnitude = (uint32_t)(-tenths);
    (void)snprintf(buffer, size, "-%lu.%01lu",
                   (unsigned long)(magnitude / 10U),
                   (unsigned long)(magnitude % 10U));
  }
  else
  {
    magnitude = (uint32_t)tenths;
    (void)snprintf(buffer, size, "%lu.%01lu",
                   (unsigned long)(magnitude / 10U),
                   (unsigned long)(magnitude % 10U));
  }
}

static void ThreePhInv_DisableAllPwm(void)
{
  PWM_Stop(PWM_TIMERA);
  PWM_Stop(PWM_TIMERB);
  PWM_Stop(PWM_TIMERC);
  s_pwmEnabled = 0U;
}

static void ThreePhInv_ReadInput(ThreePhOffInv_InputTypeDef *input)
{
  float lineVoltageBC;

  input->BusVoltage = Sample_GetTheoreticalVoltage(Sample_CH1);
  input->LineVoltageAB = Sample_GetTheoreticalVoltage(Sample_CH2);
  lineVoltageBC = Sample_GetTheoreticalVoltage(Sample_CH3);
  
  input->LineVoltageAC = input->LineVoltageAB + lineVoltageBC;
  // input->PhaseCurrentA = Sample_GetTheoreticalCurrent(Sample_CH7);
  // input->PhaseCurrentB = Sample_GetTheoreticalCurrent(Sample_CH8);
  input->PhaseCurrentA = 0.0f;
  input->PhaseCurrentB = 0.0f;
}

static void ThreePhInv_UpdateSnapshot(
  const ThreePhOffInv_InputTypeDef *input,
  const ThreePhOffInv_OutputTypeDef *output,
  VOLOOP_StatusTypeDef status,
  ThreePhInv_FaultEvent event)
{
  if (input != NULL)
  {
    s_liveSnapshot.input = *input;
  }
  if (output != NULL)
  {
    s_liveSnapshot.output = *output;
  }

  s_liveSnapshot.rawBusVoltage = Sample_GetRaw(Sample_CH1);
  s_liveSnapshot.rawLineVoltageAB = Sample_GetRaw(Sample_CH2);
  s_liveSnapshot.rawLineVoltageBC = Sample_GetRaw(Sample_CH3);
  s_liveSnapshot.rawPhaseCurrentA = Sample_GetRaw(Sample_CH7);
  s_liveSnapshot.rawPhaseCurrentB = Sample_GetRaw(Sample_CH8);
  s_liveSnapshot.state = VOLOOP_3phOffInv_GetState(&s_inverter);
  s_liveSnapshot.inverterFault =
    VOLOOP_3phOffInv_GetFaultCode(&s_inverter);
  s_liveSnapshot.ncoState = VOLOOP_NCO_GetState(&s_inverter.NCO);
  s_liveSnapshot.status = status;
  s_liveSnapshot.appFault = s_appFault;
  s_liveSnapshot.event = event;
  s_liveSnapshot.frequency = VOLOOP_3phOffInv_GetFrequency(&s_inverter);
  s_liveSnapshot.phaseQ31 = VOLOOP_3phOffInv_GetPhaseQ31(&s_inverter);
  s_liveSnapshot.pwmEnabled = s_pwmEnabled;
}

static uint8_t ThreePhInv_IsRuntimeFault(ThreePhInv_AppFaultCode fault)
{
  return ((fault == THREEPHINV_APP_FAULT_START) ||
          (fault == THREEPHINV_APP_FAULT_SET_VALUE) ||
          (fault == THREEPHINV_APP_FAULT_SET_FREQUENCY) ||
          (fault == THREEPHINV_APP_FAULT_STOP) ||
          (fault == THREEPHINV_APP_FAULT_CLEAR) ||
          (fault == THREEPHINV_APP_FAULT_SYNC) ||
          (fault == THREEPHINV_APP_FAULT_INVERTER_STATE) ||
          (fault == THREEPHINV_APP_FAULT_INVALID_OUTPUT)) ? 1U : 0U;
}

static void ThreePhInv_LatchFault(ThreePhInv_AppFaultCode fault,
                                  ThreePhInv_FaultEvent event,
                                  VOLOOP_StatusTypeDef status)
{
  if (s_appFault != THREEPHINV_APP_FAULT_NONE)
  {
    return;
  }

  ThreePhInv_DisableAllPwm();
  s_appFault = fault;
  ThreePhInv_UpdateSnapshot(NULL, NULL, status, event);
  s_liveSnapshot.appFault = fault;
  s_liveSnapshot.pwmEnabled = 0U;
  s_faultSnapshot = s_liveSnapshot;
  __DMB();
  s_lastReportValid = 1U;
  s_reportPending = 1U;
  s_displayRefreshRequested = 1U;
}

static uint8_t ThreePhInv_IsDutyValid(float duty)
{
  return (isfinite(duty) && (duty >= 0.0f) && (duty <= 1.0f)) ? 1U : 0U;
}

static uint8_t ThreePhInv_ApplyOutput(
  const ThreePhOffInv_OutputTypeDef *output)
{
  uint8_t allDisabled;
  uint8_t allEnabled;

  if (output == NULL)
  {
    ThreePhInv_DisableAllPwm();
    return 0U;
  }

  allDisabled =
    ((output->PhaseAPwmState == VOLOOP_PWM_DISABLED) &&
     (output->PhaseBPwmState == VOLOOP_PWM_DISABLED) &&
     (output->PhaseCPwmState == VOLOOP_PWM_DISABLED)) ? 1U : 0U;
  if (allDisabled != 0U)
  {
    ThreePhInv_DisableAllPwm();
    return 1U;
  }

  allEnabled =
    ((output->PhaseAPwmState == VOLOOP_PWM_ENABLE) &&
     (output->PhaseBPwmState == VOLOOP_PWM_ENABLE) &&
     (output->PhaseCPwmState == VOLOOP_PWM_ENABLE)) ? 1U : 0U;
  if ((allEnabled == 0U) ||
      (ThreePhInv_IsDutyValid(output->PhaseADuty) == 0U) ||
      (ThreePhInv_IsDutyValid(output->PhaseBDuty) == 0U) ||
      (ThreePhInv_IsDutyValid(output->PhaseCDuty) == 0U))
  {
    ThreePhInv_DisableAllPwm();
    return 0U;
  }

  PWM_SetDutyCycle(PWM_TIMERA, output->PhaseADuty);
  PWM_SetDutyCycle(PWM_TIMERB, output->PhaseBDuty);
  PWM_SetDutyCycle(PWM_TIMERC, output->PhaseCDuty);

  if (s_pwmEnabled == 0U)
  {
    PWM_Start(PWM_TIMERA);
    PWM_Start(PWM_TIMERB);
    PWM_Start(PWM_TIMERC);
    s_pwmEnabled = 1U;
  }

  return 1U;
}

static void ThreePhInv_ClearRuntimeFault(void)
{
  VOLOOP_StatusTypeDef status = VOLOOP_OK;
  ThreePhOffInv_StateTypeDef state;

  ThreePhInv_DisableAllPwm();
  if (ThreePhInv_IsRuntimeFault(s_appFault) == 0U)
  {
    return;
  }

  state = VOLOOP_3phOffInv_GetState(&s_inverter);
  if (state == THREEPHOFFINV_RUNNING)
  {
    status = VOLOOP_3phOffInv_Stop(&s_inverter);
  }
  if (status == VOLOOP_OK)
  {
    state = VOLOOP_3phOffInv_GetState(&s_inverter);
    if ((state == THREEPHOFFINV_ERROR) ||
        (state == THREEPHOFFINV_DISABLED))
    {
      status = VOLOOP_3phOffInv_ClearFaultCode(&s_inverter);
    }
    else
    {
      status = VOLOOP_INVALID_STATE;
    }
  }

  if (status == VOLOOP_OK)
  {
    s_appFault = THREEPHINV_APP_FAULT_NONE;
    ThreePhInv_UpdateSnapshot(NULL, NULL, VOLOOP_OK,
                              THREEPHINV_EVENT_CLEAR);
    s_displayRefreshRequested = 1U;
  }
  else
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_CLEAR,
                          THREEPHINV_EVENT_CLEAR, status);
  }
}

static void ThreePhInv_HandleControlRequests(void)
{
  VOLOOP_StatusTypeDef status;
  ThreePhOffInv_StateTypeDef state;

  if (s_stopClearRequested != 0U)
  {
    s_stopClearRequested = 0U;
    s_startRequested = 0U;
    s_frequencyToggleRequested = 0U;
    ThreePhInv_DisableAllPwm();

    if (s_appFault != THREEPHINV_APP_FAULT_NONE)
    {
      ThreePhInv_ClearRuntimeFault();
      return;
    }

    state = VOLOOP_3phOffInv_GetState(&s_inverter);
    if (state == THREEPHOFFINV_RUNNING)
    {
      status = VOLOOP_3phOffInv_Stop(&s_inverter);
      if (status != VOLOOP_OK)
      {
        ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_STOP,
                              THREEPHINV_EVENT_STOP, status);
      }
      else
      {
        ThreePhInv_UpdateSnapshot(NULL, NULL, status,
                                  THREEPHINV_EVENT_STOP);
        s_displayRefreshRequested = 1U;
      }
    }
    return;
  }

  if (s_frequencyToggleRequested != 0U)
  {
    float requestedFrequency;

    s_frequencyToggleRequested = 0U;
    if (s_appFault != THREEPHINV_APP_FAULT_NONE)
    {
      return;
    }

    state = VOLOOP_3phOffInv_GetState(&s_inverter);
    if ((state != THREEPHOFFINV_DISABLED) &&
        (state != THREEPHOFFINV_RUNNING))
    {
      return;
    }

    requestedFrequency =
      (s_targetOutputFrequency == THREEPHINV_OUTPUT_FREQUENCY_HZ) ?
      THREEPHINV_ALTERNATE_FREQUENCY_HZ :
      THREEPHINV_OUTPUT_FREQUENCY_HZ;
    status = VOLOOP_3phOffInv_SetFrequency(
      &s_inverter, requestedFrequency);
    if (status != VOLOOP_OK)
    {
      ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_SET_FREQUENCY,
                            THREEPHINV_EVENT_SET_FREQUENCY, status);
      return;
    }

    s_targetOutputFrequency = requestedFrequency;
    ThreePhInv_UpdateSnapshot(NULL, NULL, status,
                              THREEPHINV_EVENT_SET_FREQUENCY);
    s_displayRefreshRequested = 1U;
  }

  if (s_startRequested != 0U)
  {
    s_startRequested = 0U;
    if (s_appFault != THREEPHINV_APP_FAULT_NONE)
    {
      return;
    }

    state = VOLOOP_3phOffInv_GetState(&s_inverter);
    if (state != THREEPHOFFINV_DISABLED)
    {
      return;
    }

    ThreePhInv_DisableAllPwm();
    status = VOLOOP_3phOffInv_SetLineVoltagePeak(
      &s_inverter, s_targetLineVoltagePeak);
    if (status != VOLOOP_OK)
    {
      ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_SET_VALUE,
                            THREEPHINV_EVENT_SET_VALUE, status);
      return;
    }

    status = VOLOOP_3phOffInv_Start(&s_inverter);
    if (status != VOLOOP_OK)
    {
      ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_START,
                            THREEPHINV_EVENT_START, status);
    }
    else
    {
      ThreePhInv_UpdateSnapshot(NULL, NULL, status,
                                THREEPHINV_EVENT_START);
      s_displayRefreshRequested = 1U;
    }
  }
}

static void ThreePhInv_ServiceEncoder(void)
{
  int16_t delta;
  float requestedVoltage;
  VOLOOP_StatusTypeDef status;
  ThreePhOffInv_StateTypeDef state;

  delta = Encoder_PopCount();
  if (delta == 0)
  {
    return;
  }
  if (s_appFault != THREEPHINV_APP_FAULT_NONE)
  {
    return;
  }

  state = VOLOOP_3phOffInv_GetState(&s_inverter);
  if ((state != THREEPHOFFINV_DISABLED) &&
      (state != THREEPHOFFINV_RUNNING))
  {
    return;
  }

  requestedVoltage =
    s_targetLineVoltagePeak +
    ((float)delta * THREEPHINV_TARGET_LINE_VOLTAGE_STEP_V);
  if (requestedVoltage < THREEPHINV_TARGET_LINE_VOLTAGE_MIN_V)
  {
    requestedVoltage = THREEPHINV_TARGET_LINE_VOLTAGE_MIN_V;
  }
  else if (requestedVoltage > THREEPHINV_TARGET_LINE_VOLTAGE_MAX_V)
  {
    requestedVoltage = THREEPHINV_TARGET_LINE_VOLTAGE_MAX_V;
  }
  if (requestedVoltage == s_targetLineVoltagePeak)
  {
    return;
  }

  status = VOLOOP_3phOffInv_SetLineVoltagePeak(
    &s_inverter, requestedVoltage);
  if (status != VOLOOP_OK)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_SET_VALUE,
                          THREEPHINV_EVENT_SET_VALUE, status);
    return;
  }

  s_targetLineVoltagePeak = requestedVoltage;
  s_displayRefreshRequested = 1U;
}

static void ThreePhInv_CopyLiveSnapshot(ThreePhInv_Snapshot *snapshot)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  *snapshot = s_liveSnapshot;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static void ThreePhInv_CopyFaultSnapshot(ThreePhInv_Snapshot *snapshot)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  *snapshot = s_faultSnapshot;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static const char *ThreePhInv_StateText(ThreePhOffInv_StateTypeDef state)
{
  switch (state)
  {
    case THREEPHOFFINV_DISABLED:
      return "OFF";
    case THREEPHOFFINV_RUNNING:
      return "RUN";
    case THREEPHOFFINV_ERROR:
      return "FAULT";
    case THREEPHOFFINV_RESET:
    default:
      return "RESET";
  }
}

static void ThreePhInv_DrawDisplay(void)
{
  ThreePhInv_Snapshot snapshot;
  char line[THREEPHINV_DISPLAY_LINE_SIZE];
  char first[12];
  char second[12];

  ThreePhInv_CopyLiveSnapshot(&snapshot);
  (void)OLEDGFX_Clear();

  if (snapshot.appFault != THREEPHINV_APP_FAULT_NONE)
  {
    (void)snprintf(line, sizeof(line), "FAULT A:%u",
                   (unsigned int)snapshot.appFault);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1,
                       line, OLEDGFX_Clip);
    (void)snprintf(line, sizeof(line), "LIB:%u F:%u",
                   (unsigned int)snapshot.state,
                   (unsigned int)snapshot.inverterFault);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2,
                       line, OLEDGFX_Clip);
    (void)snprintf(line, sizeof(line), "ST:%u N:%u E:%u",
                   (unsigned int)snapshot.status,
                   (unsigned int)snapshot.ncoState,
                   (unsigned int)snapshot.event);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3,
                       line, OLEDGFX_Clip);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4,
                       "PWM:OFF B2 CLR", OLEDGFX_Clip);
  }
  else
  {
    (void)snprintf(line, sizeof(line), "S:%s P:%s F:%u",
                   ThreePhInv_StateText(snapshot.state),
                   (snapshot.pwmEnabled != 0U) ? "ON" : "OFF",
                   (unsigned int)(snapshot.frequency + 0.5f));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1,
                       line, OLEDGFX_Clip);

    ThreePhInv_FormatTenths(first, sizeof(first),
                            snapshot.input.BusVoltage);
    ThreePhInv_FormatTenths(second, sizeof(second),
                            s_targetLineVoltagePeak);
    (void)snprintf(line, sizeof(line), "B:%s T:%s", first, second);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2,
                       line, OLEDGFX_Clip);

    ThreePhInv_FormatTenths(first, sizeof(first),
                            snapshot.input.LineVoltageAB);
    ThreePhInv_FormatTenths(
      second, sizeof(second),
      snapshot.input.LineVoltageAC - snapshot.input.LineVoltageAB);
    (void)snprintf(line, sizeof(line), "AB:%s BC:%s", first, second);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3,
                       line, OLEDGFX_Clip);

    ThreePhInv_FormatTenths(first, sizeof(first),
                            snapshot.input.PhaseCurrentA);
    ThreePhInv_FormatTenths(second, sizeof(second),
                            snapshot.input.PhaseCurrentB);
    (void)snprintf(line, sizeof(line), "IA:%s IB:%s", first, second);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4,
                       line, OLEDGFX_Clip);
  }

  (void)OLEDGFX_Submit();
}

static void ThreePhInv_ServiceDisplay(void)
{
  uint32_t now;

  if (s_oledAvailable == 0U)
  {
    return;
  }

  now = HAL_GetTick();
  if ((s_displayRefreshRequested == 0U) &&
      ((now - s_lastDisplayTick) < THREEPHINV_DISPLAY_PERIOD_MS))
  {
    return;
  }

  s_displayRefreshRequested = 0U;
  s_lastDisplayTick = now;
  ThreePhInv_DrawDisplay();
}

static void ThreePhInv_ServiceSerialHealth(void)
{
  serial_event_mask_t events;

  if (s_serialAvailable == 0U)
  {
    return;
  }

  events = serial_stream_take_events();
  if ((events & SERIAL_EVENT_RX_OVERFLOW) != 0U)
  {
    (void)serial_stream_clear_rx_overflow();
  }
  if ((events & SERIAL_EVENT_TX_ERROR) != 0U)
  {
    (void)serial_stream_take_tx_errors();
    if (serial_stream_get_tx_state() == SERIAL_TX_STATE_FAULT)
    {
      (void)serial_stream_recover_tx();
    }
  }
  if ((events & SERIAL_EVENT_RX_ERROR) != 0U)
  {
    (void)serial_stream_take_rx_errors();
    if (serial_stream_get_rx_state() == SERIAL_RX_STATE_FAULT)
    {
      (void)serial_stream_recover_rx();
    }
  }
}

static void ThreePhInv_ServiceSerialReport(void)
{
  ThreePhInv_Snapshot snapshot;
  int length;
  uint32_t primask;

  ThreePhInv_ServiceSerialHealth();

  primask = __get_PRIMASK();
  __disable_irq();
  if ((s_resendRequested != 0U) && (s_lastReportValid != 0U))
  {
    s_reportPending = 1U;
    s_resendRequested = 0U;
  }
  else if (s_resendRequested != 0U)
  {
    s_resendRequested = 0U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }

  if ((s_serialAvailable == 0U) || (s_reportPending == 0U) ||
      (s_lastReportValid == 0U))
  {
    return;
  }

  ThreePhInv_CopyFaultSnapshot(&snapshot);
  length = snprintf(
    s_serialReport, sizeof(s_serialReport),
    "3PH INV ERROR event=%u app=%u state=%u fault=%u nco=%u status=%u "
    "freq_mHz=%ld phase_q31=%ld raw_bus=%u raw_ab=%u raw_bc=%u "
    "raw_ia=%u raw_ib=%u bus_dV=%ld ab_dV=%ld bc_dV=%ld ac_dV=%ld "
    "ia_dA=%ld ib_dA=%ld pwm_a=%u duty_a_ppm=%ld pwm_b=%u "
    "duty_b_ppm=%ld pwm_c=%u duty_c_ppm=%ld pwm=off\r\n",
    (unsigned int)snapshot.event,
    (unsigned int)snapshot.appFault,
    (unsigned int)snapshot.state,
    (unsigned int)snapshot.inverterFault,
    (unsigned int)snapshot.ncoState,
    (unsigned int)snapshot.status,
    (long)ThreePhInv_ScaleFloat(
      snapshot.frequency, THREEPHINV_FREQUENCY_MILLIHZ_SCALE),
    (long)snapshot.phaseQ31,
    (unsigned int)snapshot.rawBusVoltage,
    (unsigned int)snapshot.rawLineVoltageAB,
    (unsigned int)snapshot.rawLineVoltageBC,
    (unsigned int)snapshot.rawPhaseCurrentA,
    (unsigned int)snapshot.rawPhaseCurrentB,
    (long)ThreePhInv_ScaleFloat(
      snapshot.input.BusVoltage, THREEPHINV_VALUE_TENTHS_SCALE),
    (long)ThreePhInv_ScaleFloat(
      snapshot.input.LineVoltageAB, THREEPHINV_VALUE_TENTHS_SCALE),
    (long)ThreePhInv_ScaleFloat(
      snapshot.input.LineVoltageAC - snapshot.input.LineVoltageAB,
      THREEPHINV_VALUE_TENTHS_SCALE),
    (long)ThreePhInv_ScaleFloat(
      snapshot.input.LineVoltageAC, THREEPHINV_VALUE_TENTHS_SCALE),
    (long)ThreePhInv_ScaleFloat(
      snapshot.input.PhaseCurrentA, THREEPHINV_VALUE_TENTHS_SCALE),
    (long)ThreePhInv_ScaleFloat(
      snapshot.input.PhaseCurrentB, THREEPHINV_VALUE_TENTHS_SCALE),
    (unsigned int)snapshot.output.PhaseAPwmState,
    (long)ThreePhInv_ScaleFloat(
      snapshot.output.PhaseADuty, THREEPHINV_DUTY_PPM_SCALE),
    (unsigned int)snapshot.output.PhaseBPwmState,
    (long)ThreePhInv_ScaleFloat(
      snapshot.output.PhaseBDuty, THREEPHINV_DUTY_PPM_SCALE),
    (unsigned int)snapshot.output.PhaseCPwmState,
    (long)ThreePhInv_ScaleFloat(
      snapshot.output.PhaseCDuty, THREEPHINV_DUTY_PPM_SCALE));

  if ((length > 0) && ((size_t)length < sizeof(s_serialReport)) &&
      (serial_stream_try_write(s_serialReport, (size_t)length) ==
       SERIAL_STATUS_OK))
  {
    s_reportPending = 0U;
  }
}

void Scheduler_Button1Callback(void)
{
  s_startRequested = 1U;
}

void Scheduler_Button2Callback(void)
{
  s_stopClearRequested = 1U;
}

void Scheduler_Button3Callback(void)
{
  s_resendRequested = 1U;
}

void Scheduler_EncoderButtonCallback(void)
{
  s_frequencyToggleRequested = 1U;
}

void App_HRTIM_RepetitionEventCallback(void)
{
  ThreePhOffInv_InputTypeDef input = { 0 };
  ThreePhOffInv_OutputTypeDef output = { 0 };
  VOLOOP_StatusTypeDef status;
  ThreePhOffInv_StateTypeDef state;

  if (s_controlReady == 0U)
  {
    ThreePhInv_DisableAllPwm();
    return;
  }

  ThreePhInv_HandleControlRequests();
  ThreePhInv_ReadInput(&input);
  state = VOLOOP_3phOffInv_GetState(&s_inverter);

  if (s_appFault != THREEPHINV_APP_FAULT_NONE)
  {
    ThreePhInv_DisableAllPwm();
    ThreePhInv_UpdateSnapshot(&input, NULL, s_liveSnapshot.status,
                              s_liveSnapshot.event);
    return;
  }

  if (state == THREEPHOFFINV_ERROR)
  {
    ThreePhInv_UpdateSnapshot(&input, NULL, VOLOOP_INVALID_STATE,
                              THREEPHINV_EVENT_STATE);
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_INVERTER_STATE,
                          THREEPHINV_EVENT_STATE, VOLOOP_INVALID_STATE);
    return;
  }

  if (state != THREEPHOFFINV_RUNNING)
  {
    ThreePhInv_DisableAllPwm();
    ThreePhInv_UpdateSnapshot(&input, NULL, VOLOOP_OK,
                              THREEPHINV_EVENT_NONE);
    return;
  }

  status = VOLOOP_3phOffInv_Sync(&s_inverter, &input, &output);
  ThreePhInv_UpdateSnapshot(&input, &output, status,
                            THREEPHINV_EVENT_SYNC);
  if (status != VOLOOP_OK)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_SYNC,
                          THREEPHINV_EVENT_SYNC, status);
    return;
  }

  if (VOLOOP_3phOffInv_GetState(&s_inverter) == THREEPHOFFINV_ERROR)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_INVERTER_STATE,
                          THREEPHINV_EVENT_STATE, VOLOOP_INVALID_STATE);
    return;
  }

  if (ThreePhInv_ApplyOutput(&output) == 0U)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_INVALID_OUTPUT,
                          THREEPHINV_EVENT_OUTPUT, VOLOOP_INVALID_PARAM);
    return;
  }

  ThreePhInv_UpdateSnapshot(&input, &output, status,
                            THREEPHINV_EVENT_NONE);
}

void threePhaseInv_Run(void)
{
  PID_InitTypeDef voltageDPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = THREEPHINV_VOLTAGE_PI_GAIN,
      .zero = THREEPHINV_VOLTAGE_PI_ZERO_HZ,
      .triggerFrequency = THREEPHINV_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef voltageQPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = THREEPHINV_VOLTAGE_PI_GAIN,
      .zero = THREEPHINV_VOLTAGE_PI_ZERO_HZ,
      .triggerFrequency = THREEPHINV_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef currentDPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = THREEPHINV_CURRENT_PI_GAIN,
      .zero = THREEPHINV_CURRENT_PI_ZERO_HZ,
      .triggerFrequency = THREEPHINV_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef currentQPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = THREEPHINV_CURRENT_PI_GAIN,
      .zero = THREEPHINV_CURRENT_PI_ZERO_HZ,
      .triggerFrequency = THREEPHINV_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  NCO_InitTypeDef nco = {
    .triggerFrequency = THREEPHINV_CONTROL_FREQUENCY_HZ_U32,
    .initialFrequency = THREEPHINV_OUTPUT_FREQUENCY_HZ,
    .initialRad = THREEPHINV_INITIAL_PHASE_RAD,
  };
  ThreePhOffInv_ConfigTypeDef config = {
    .LineOverVoltageThreshold = THREEPHINV_LINE_OVERVOLTAGE_V,
    .PhaseOverCurrentThreshold = THREEPHINV_PHASE_OVERCURRENT_A,
    .BusUnderVoltageThreshold = THREEPHINV_BUS_UNDERVOLTAGE_V,
    .BusOverVoltageThreshold = THREEPHINV_BUS_OVERVOLTAGE_V,
  };
  ThreePhOffInv_InitTypeDef init = {
    .NCOInit = &nco,
    .Config = &config,
    .VoltageDControllerInit = &voltageDPi,
    .VoltageQControllerInit = &voltageQPi,
    .CurrentDControllerInit = &currentDPi,
    .CurrentQControllerInit = &currentQPi,
  };
  VOLOOP_StatusTypeDef inverterStatus;

  ThreePhInv_DisableAllPwm();

  if (serial_stream_init(&huart1) == SERIAL_STATUS_OK)
  {
    if (serial_stream_start() == SERIAL_STATUS_OK)
    {
      s_serialAvailable = 1U;
    }
    else
    {
      ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_SERIAL_START,
                            THREEPHINV_EVENT_INIT, VOLOOP_ERROR);
    }
  }
  else
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_SERIAL_INIT,
                          THREEPHINV_EVENT_INIT, VOLOOP_ERROR);
  }

  if (OLEDGFX_Init() == OLEDGFX_OK)
  {
    s_oledAvailable = 1U;
  }
  else
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_OLED_INIT,
                          THREEPHINV_EVENT_INIT, VOLOOP_ERROR);
  }

  if (Sample_Init() != SAMPLE_OK)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_SAMPLE_INIT,
                          THREEPHINV_EVENT_INIT, VOLOOP_ERROR);
  }
  if (PWM_Init(PWM_TIMERA) != HAL_OK)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_PWM_A_INIT,
                          THREEPHINV_EVENT_INIT, VOLOOP_ERROR);
  }
  if (PWM_Init(PWM_TIMERB) != HAL_OK)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_PWM_B_INIT,
                          THREEPHINV_EVENT_INIT, VOLOOP_ERROR);
  }
  if (PWM_Init(PWM_TIMERC) != HAL_OK)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_PWM_C_INIT,
                          THREEPHINV_EVENT_INIT, VOLOOP_ERROR);
  }
  ThreePhInv_DisableAllPwm();
  Encoder_Init();

  inverterStatus = VOLOOP_3phOffInv_Init(&s_inverter, &init);
  if (inverterStatus != VOLOOP_OK)
  {
    ThreePhInv_LatchFault(THREEPHINV_APP_FAULT_INVERTER_INIT,
                          THREEPHINV_EVENT_INIT, inverterStatus);
  }

  ThreePhInv_UpdateSnapshot(NULL, NULL, inverterStatus,
                            THREEPHINV_EVENT_NONE);
  Scheduler_Init();
  if (s_appFault == THREEPHINV_APP_FAULT_NONE)
  {
    s_controlReady = 1U;
  }

  while (1)
  {
    ThreePhInv_ServiceEncoder();
    ThreePhInv_ServiceSerialReport();
    ThreePhInv_ServiceDisplay();
  }
}
