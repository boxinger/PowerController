#include "pfcapp.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "PWM.h"
#include "analogOutput.h"
#include "main.h"
#include "oledgfx.h"
#include "sample.h"
#include "serial_stream.h"
#include "usart.h"
#include "voloop_pfc.h"

/* Avoid inheriting the weak callback attribute from scheduler.h here. */
void Scheduler_Init(void);

/* PFC power-stage and controller configuration. Tune on a current-limited bench. */
#define APP_PFC_HRTIM_FREQUENCY_U32        (10000U)
#define APP_PFC_CONTROL_FREQUENCY_HZ       (10000.0f)
#define APP_PFC_CONTROL_FREQUENCY_U32      (10000U)
#define APP_PFC_CONTROL_DIVIDER             \
  (APP_PFC_HRTIM_FREQUENCY_U32 / APP_PFC_CONTROL_FREQUENCY_U32)
#define APP_PFC_LINE_FREQUENCY_HZ          (50.0f)
#define APP_PFC_TARGET_BUS_VOLTAGE_V       (65.0f)
#define APP_PFC_MAX_GRID_CURRENT_A         (10.0f)
#define APP_PFC_BUS_OVERVOLTAGE_V          (100.0f)
#define APP_PFC_GRID_OVERCURRENT_A         (10.2f)
#define APP_PFC_GRID_CURRENT_POLARITY       (-1.0f)
#define APP_PFC_MIN_HIGH_FREQUENCY_DUTY    (0.05f)
#define APP_PFC_MAX_HIGH_FREQUENCY_DUTY    (0.95f)
#define APP_PFC_ZERO_CROSSING_DEADBAND     (0.20f)
#define APP_PFC_LINE_DETECT_THRESHOLD_V     (1.0f)
#define APP_PFC_LINE_DETECT_WINDOW_SAMPLES  \
  (APP_PFC_CONTROL_FREQUENCY_U32 / 20U)

#define APP_PFC_PLL_GAIN                   (4.24f)
#define APP_PFC_PLL_ZERO_HZ                (2.12f)
#define APP_PFC_BUS_VOLTAGE_GAIN           (0.00118f)
#define APP_PFC_BUS_VOLTAGE_ZERO_HZ        (35.31f)
#define APP_PFC_GRID_CURRENT_GAIN          (0.0513f)
#define APP_PFC_GRID_CURRENT_ZERO_HZ       (400.21f)

#define APP_DISPLAY_PERIOD_MS              (200U)
#define APP_DISPLAY_LINE_SIZE              (40U)
#define APP_SERIAL_REPORT_SIZE             (384U)
#define APP_DUTY_ZERO_TOLERANCE             (1.0e-6f)
#define APP_DAC_SIGNED_SCALE                \
  (0.5f * (float)AnalogOutput_DACMaxRawValue)

typedef enum {
  APP_FAULT_NONE = 0U,
  APP_FAULT_SERIAL_INIT,
  APP_FAULT_SERIAL_START,
  APP_FAULT_OLED_INIT,
  APP_FAULT_SAMPLE_INIT,
  APP_FAULT_PWM_A_INIT,
  APP_FAULT_PWM_B_INIT,
  APP_FAULT_PWM_F_INIT,
  APP_FAULT_PFC_INIT,
  APP_FAULT_PFC_SET_VALUE,
  APP_FAULT_PFC_SYNC,
  APP_FAULT_INVALID_OUTPUT
} App_FaultCode;

typedef enum {
  APP_REPORT_NONE = 0U,
  APP_REPORT_INIT_FAULT,
  APP_REPORT_PFC_FAULT,
  APP_REPORT_START_FAILED,
  APP_REPORT_STOP_FAILED,
  APP_REPORT_CLEAR_FAILED,
  APP_REPORT_SERIAL_TX_FAULT,
  APP_REPORT_SERIAL_RX_FAULT
} App_ReportCode;

typedef struct {
  float gridVoltage;
  float gridCurrent;
  float busVoltage;
  float currentReference;
  float currentAmplitudeReference;
  float modulation;
  float leftDuty;
  float rightDuty;
  float pllFrequency;
  float pllRequestedFrequency;
  float pllPhaseError;
  float pllPeakVoltage;
  float pllDcVoltage;
  float pllIntegral;
  int32_t pllPhaseQ31;
  uint16_t gridVoltageRaw;
  uint16_t gridCurrentRaw;
  uint16_t busVoltageRaw;
  PFC_StateTypeDef state;
  PFC_FaultCodeTypeDef pfcFault;
  PLL_LockStateTypeDef pllLock;
  PLL_StateTypeDef pllState;
  NCO_StateTypeDef ncoState;
  App_FaultCode appFault;
} App_DisplaySnapshot;

static PFC_HandleTypeDef s_pfc;
static volatile uint8_t s_controlReady = 0U;
static volatile uint8_t s_leftPwmEnabled = 0U;
static volatile uint8_t s_rightPwmEnabled = 0U;
static volatile uint8_t s_startRequested = 0U;
static volatile uint8_t s_stopClearRequested = 0U;
static volatile uint8_t s_linePresent = 0U;
static volatile uint8_t s_displayPage = 0U;
static volatile uint8_t s_displayRefreshRequested = 1U;
static volatile uint8_t s_reportPending = 0U;
static volatile uint8_t s_lastReportValid = 0U;
static volatile uint8_t s_resendRequested = 0U;
static volatile uint8_t s_faultSnapshotValid = 0U;
static volatile App_ReportCode s_reportCode = APP_REPORT_NONE;
static volatile App_ReportCode s_lastReportCode = APP_REPORT_NONE;
static volatile App_FaultCode s_appFault = APP_FAULT_NONE;
static volatile PFC_FaultCodeTypeDef s_reportPfcFault = PFC_FAULT_NONE;
static volatile PFC_FaultCodeTypeDef s_lastReportPfcFault = PFC_FAULT_NONE;
static volatile uint32_t s_reportSerialErrors = 0U;
static volatile uint32_t s_lastReportSerialErrors = 0U;
static volatile serial_status_t s_reportSerialRecoveryStatus = SERIAL_STATUS_OK;
static volatile serial_status_t s_lastReportSerialRecoveryStatus = SERIAL_STATUS_OK;
static volatile App_DisplaySnapshot s_displaySnapshot;
static volatile App_DisplaySnapshot s_faultSnapshot;
static volatile App_DisplaySnapshot s_reportSnapshot;
static volatile App_DisplaySnapshot s_lastReportSnapshot;
static volatile float s_lastLeftDuty = 0.0f;
static volatile float s_lastRightDuty = 0.0f;
static volatile float s_lastCurrentReference = 0.0f;
static volatile float s_lastCurrentAmplitudeReference = 0.0f;

static uint8_t s_serialAvailable = 0U;
static uint8_t s_oledAvailable = 0U;
static uint32_t s_lastDisplayTick = 0U;
static char s_serialReport[APP_SERIAL_REPORT_SIZE];

static void App_DisableAllPwm(void);
static void App_DrawDisplay(void);
static void App_CaptureFaultSnapshot(void);
static void App_HandleControlRequests(void);
static void App_LatchFault(App_FaultCode fault);
static void App_QueueReport(App_ReportCode report, PFC_FaultCodeTypeDef pfcFault);
static void App_QueueSerialReport(App_ReportCode report, uint32_t errors,
                                  serial_status_t recoveryStatus);
static void App_ServiceDisplay(void);
static void App_ServiceSerial(void);
static void App_UpdateModulationDac(void);
static uint8_t App_UpdateLinePresence(float gridVoltage);
static void App_UpdateDisplaySnapshot(const PFC_InputTypeDef *input,
                                      const PFC_OutputTypeDef *output);

static void App_QueueReportDetails(App_ReportCode report,
                                   PFC_FaultCodeTypeDef pfcFault,
                                   uint32_t serialErrors,
                                   serial_status_t serialRecoveryStatus)
{
  App_DisplaySnapshot snapshot;
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if (s_reportPending == 0U)
  {
    snapshot = (s_faultSnapshotValid != 0U)
                 ? s_faultSnapshot : s_displaySnapshot;
    s_reportCode = report;
    s_reportPfcFault = pfcFault;
    s_reportSerialErrors = serialErrors;
    s_reportSerialRecoveryStatus = serialRecoveryStatus;
    s_reportSnapshot = snapshot;
    s_lastReportCode = report;
    s_lastReportPfcFault = pfcFault;
    s_lastReportSerialErrors = serialErrors;
    s_lastReportSerialRecoveryStatus = serialRecoveryStatus;
    s_lastReportSnapshot = snapshot;
    s_lastReportValid = 1U;
    __DMB();
    s_reportPending = 1U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static void App_QueueReport(App_ReportCode report, PFC_FaultCodeTypeDef pfcFault)
{
  App_QueueReportDetails(report, pfcFault, 0U, SERIAL_STATUS_OK);
}

static void App_QueueSerialReport(App_ReportCode report, uint32_t errors,
                                  serial_status_t recoveryStatus)
{
  App_QueueReportDetails(report, PFC_FAULT_NONE, errors, recoveryStatus);
}

static void App_LatchFault(App_FaultCode fault)
{
  if (s_appFault == APP_FAULT_NONE)
  {
    s_appFault = fault;
    App_QueueReport(APP_REPORT_INIT_FAULT, PFC_FAULT_NONE);
  }
  s_displayRefreshRequested = 1U;
}

static void App_CaptureFaultSnapshot(void)
{
  if (s_faultSnapshotValid == 0U)
  {
    s_faultSnapshot = s_displaySnapshot;
    s_faultSnapshot.leftDuty = s_lastLeftDuty;
    s_faultSnapshot.rightDuty = s_lastRightDuty;
    s_faultSnapshot.currentReference = s_lastCurrentReference;
    s_faultSnapshot.currentAmplitudeReference =
      s_lastCurrentAmplitudeReference;
    __DMB();
    s_faultSnapshotValid = 1U;
  }
}

static void App_DisableAllPwm(void)
{
  if (s_leftPwmEnabled != 0U)
  {
    PWM_Stop(PWM_TIMERA);
    s_leftPwmEnabled = 0U;
  }
  if (s_rightPwmEnabled != 0U)
  {
    PWM_Stop(PWM_TIMERB);
    s_rightPwmEnabled = 0U;
  }
}

static void App_UpdateModulationDac(void)
{
  float modulation = s_pfc.Modulation;
  float raw;

  if (!isfinite(modulation))
  {
    modulation = 0.0f;
  }
  else if (modulation < -1.0f)
  {
    modulation = -1.0f;
  }
  else if (modulation > 1.0f)
  {
    modulation = 1.0f;
  }

  raw = (modulation + 1.0f) * APP_DAC_SIGNED_SCALE;
  if (raw <= 0.0f)
  {
    AnalogOutput_SetRawValue(0U);
  }
  else if (raw >= (float)AnalogOutput_DACMaxRawValue)
  {
    AnalogOutput_SetRawValue((uint16_t)AnalogOutput_DACMaxRawValue);
  }
  else
  {
    AnalogOutput_SetRawValue((uint16_t)(raw + 0.5f));
  }
}

static uint8_t App_IsDutyValid(float duty)
{
  if (!isfinite(duty))
  {
    return 0U;
  }
  if (fabsf(duty) <= APP_DUTY_ZERO_TOLERANCE)
  {
    return 1U;
  }
  return ((duty >= APP_PFC_MIN_HIGH_FREQUENCY_DUTY) &&
          (duty <= APP_PFC_MAX_HIGH_FREQUENCY_DUTY)) ? 1U : 0U;
}

static void App_SetLegDuty(PWM_TimerIdTypeDef timer, float duty)
{
  if (fabsf(duty) <= APP_DUTY_ZERO_TOLERANCE)
  {
    PWM_SetCompareRaw(timer, 0U);
  }
  else
  {
    PWM_SetDutyCycle(timer, duty);
  }
}

static uint8_t App_ApplyPfcOutput(const PFC_OutputTypeDef *output)
{
  if (output == NULL)
  {
    return 0U;
  }

  if ((output->LeftLegPwmState == VOLOOP_PWM_DISABLED) &&
      (output->RightLegPwmState == VOLOOP_PWM_DISABLED))
  {
    App_DisableAllPwm();
    return 1U;
  }

  if ((output->LeftLegPwmState != VOLOOP_PWM_ENABLE) ||
      (output->RightLegPwmState != VOLOOP_PWM_ENABLE) ||
      (App_IsDutyValid(output->LeftLegDuty) == 0U) ||
      (App_IsDutyValid(output->RightLegDuty) == 0U))
  {
    App_DisableAllPwm();
    return 0U;
  }

  App_SetLegDuty(PWM_TIMERA, output->LeftLegDuty);
  App_SetLegDuty(PWM_TIMERB, output->RightLegDuty);
  s_lastLeftDuty = output->LeftLegDuty;
  s_lastRightDuty = output->RightLegDuty;

  if (s_leftPwmEnabled == 0U)
  {
    PWM_Start(PWM_TIMERA);
    s_leftPwmEnabled = 1U;
  }
  if (s_rightPwmEnabled == 0U)
  {
    PWM_Start(PWM_TIMERB);
    s_rightPwmEnabled = 1U;
  }

  return 1U;
}

static void App_HandleControlRequests(void)
{
  PFC_StateTypeDef state;
  VOLOOP_StatusTypeDef status;

  if (s_stopClearRequested != 0U)
  {
    s_stopClearRequested = 0U;
    s_startRequested = 0U;
    state = VOLOOP_PFC_GetState(&s_pfc);

    if (state == PFC_ERROR)
    {
      status = VOLOOP_PFC_ClearFaultCode(&s_pfc);
      if (status != VOLOOP_OK)
      {
        App_QueueReport(APP_REPORT_CLEAR_FAILED,
                        VOLOOP_PFC_GetFaultCode(&s_pfc));
      }
      else
      {
        s_faultSnapshotValid = 0U;
      }
    }
    else if ((state == PFC_WAIT_PLL) || (state == PFC_RUNNING) ||
             (state == PFC_CURRENT_LIMIT))
    {
      status = VOLOOP_PFC_Stop(&s_pfc);
      App_DisableAllPwm();
      if (status != VOLOOP_OK)
      {
        App_QueueReport(APP_REPORT_STOP_FAILED,
                        VOLOOP_PFC_GetFaultCode(&s_pfc));
      }
    }
    s_displayRefreshRequested = 1U;
    return;
  }

  if (s_startRequested != 0U)
  {
    s_startRequested = 0U;
    if ((s_appFault == APP_FAULT_NONE) &&
        (s_linePresent != 0U) &&
        (VOLOOP_PFC_GetState(&s_pfc) == PFC_DISABLED) &&
        (VOLOOP_PFC_GetFaultCode(&s_pfc) == PFC_FAULT_NONE))
    {
      status = VOLOOP_PFC_Start(&s_pfc);
      if (status != VOLOOP_OK)
      {
        App_DisableAllPwm();
        App_QueueReport(APP_REPORT_START_FAILED,
                        VOLOOP_PFC_GetFaultCode(&s_pfc));
      }
    }
    else
    {
      App_QueueReport(APP_REPORT_START_FAILED,
                      VOLOOP_PFC_GetFaultCode(&s_pfc));
    }
    s_displayRefreshRequested = 1U;
  }
}

static uint8_t App_UpdateLinePresence(float gridVoltage)
{
  static uint32_t positiveAge = APP_PFC_LINE_DETECT_WINDOW_SAMPLES + 1U;
  static uint32_t negativeAge = APP_PFC_LINE_DETECT_WINDOW_SAMPLES + 1U;
  uint8_t previousState = s_linePresent;

  if (isfinite(gridVoltage) &&
      (gridVoltage >= APP_PFC_LINE_DETECT_THRESHOLD_V))
  {
    positiveAge = 0U;
  }
  else if (positiveAge <= APP_PFC_LINE_DETECT_WINDOW_SAMPLES)
  {
    positiveAge++;
  }

  if (isfinite(gridVoltage) &&
      (gridVoltage <= -APP_PFC_LINE_DETECT_THRESHOLD_V))
  {
    negativeAge = 0U;
  }
  else if (negativeAge <= APP_PFC_LINE_DETECT_WINDOW_SAMPLES)
  {
    negativeAge++;
  }

  s_linePresent =
    ((positiveAge <= APP_PFC_LINE_DETECT_WINDOW_SAMPLES) &&
     (negativeAge <= APP_PFC_LINE_DETECT_WINDOW_SAMPLES)) ? 1U : 0U;
  if (s_linePresent != previousState)
  {
    s_displayRefreshRequested = 1U;
  }

  return s_linePresent;
}

static void App_UpdateDisplaySnapshot(const PFC_InputTypeDef *input,
                                      const PFC_OutputTypeDef *output)
{
  if (input != NULL)
  {
    s_displaySnapshot.gridVoltage = input->GridVoltage;
    s_displaySnapshot.gridCurrent = input->GridCurrent;
    s_displaySnapshot.busVoltage = input->BusVoltage;
    s_displaySnapshot.gridVoltageRaw = Sample_GetRaw(Sample_CH1);
    s_displaySnapshot.gridCurrentRaw = Sample_GetRaw(Sample_CH2);
    s_displaySnapshot.busVoltageRaw = Sample_GetRaw(Sample_CH15);
  }
  s_displaySnapshot.currentReference = VOLOOP_PFC_GetCurrentReference(&s_pfc);
  s_displaySnapshot.currentAmplitudeReference =
    VOLOOP_PFC_GetCurrentAmplitudeReference(&s_pfc);
  s_displaySnapshot.modulation = VOLOOP_PFC_GetModulation(&s_pfc);
  s_displaySnapshot.state = VOLOOP_PFC_GetState(&s_pfc);
  s_displaySnapshot.pfcFault = VOLOOP_PFC_GetFaultCode(&s_pfc);
  s_displaySnapshot.pllLock = VOLOOP_PFC_GetPLLLockState(&s_pfc);
  s_displaySnapshot.pllState = s_pfc.PLL.State;
  s_displaySnapshot.ncoState = s_pfc.PLL.NCO.State;
  s_displaySnapshot.pllFrequency = s_pfc.PLL.Frequency;
  s_displaySnapshot.pllPhaseQ31 = s_pfc.PLL.PhaseQ31;
  s_displaySnapshot.pllPhaseError = s_pfc.PLL.LoopFilter.PreviousError;
  s_displaySnapshot.pllIntegral = s_pfc.PLL.LoopFilter.Integral;
  s_displaySnapshot.pllRequestedFrequency =
    s_pfc.PLL.NominalFrequency +
    (s_pfc.PLL.LoopFilter.KpDiscrete *
     s_pfc.PLL.LoopFilter.PreviousError) +
    (s_pfc.PLL.LoopFilter.KiDiscrete *
     s_pfc.PLL.LoopFilter.Integral);
  s_displaySnapshot.pllPeakVoltage = s_pfc.PLL.peakValue;
  s_displaySnapshot.pllDcVoltage = s_pfc.PLL.dcValue;
  if (s_linePresent == 0U)
  {
    s_displaySnapshot.pllLock = PLL_NO_SIGNAL;
  }
  s_displaySnapshot.appFault = s_appFault;
  if (output != NULL)
  {
    s_displaySnapshot.leftDuty = output->LeftLegDuty;
    s_displaySnapshot.rightDuty = output->RightLegDuty;
  }
  else
  {
    s_displaySnapshot.leftDuty = 0.0f;
    s_displaySnapshot.rightDuty = 0.0f;
  }
}

static const char *App_StateText(PFC_StateTypeDef state)
{
  switch (state)
  {
    case PFC_DISABLED:
      return "DIS";
    case PFC_WAIT_PLL:
      return "WAIT";
    case PFC_RUNNING:
      return "RUN";
    case PFC_CURRENT_LIMIT:
      return "LIMIT";
    case PFC_ERROR:
      return "ERR";
    default:
      return "RESET";
  }
}

static char App_PllText(PLL_LockStateTypeDef state)
{
  if (state == PLL_LOCKED)
  {
    return 'L';
  }
  if (state == PLL_NO_SIGNAL)
  {
    return 'N';
  }
  return 'U';
}

static int32_t App_ScaleFloat(float value, float scale)
{
  if (!isfinite(value) || !isfinite(scale))
  {
    return 0;
  }
  return (int32_t)lroundf(value * scale);
}

static int32_t App_PhaseQ31ToMilliDegrees(int32_t phaseQ31)
{
  return App_ScaleFloat((float)phaseQ31,
                        180000.0f / 2147483648.0f);
}

static uint32_t App_Magnitude(int32_t value)
{
  if (value < 0)
  {
    return (uint32_t)(-(value + 1)) + 1U;
  }
  return (uint32_t)value;
}

static void App_FormatDeci(char *buffer, size_t size, const char *label,
                           float value, const char *unit)
{
  int32_t scaled = App_ScaleFloat(value, 10.0f);
  uint32_t magnitude = App_Magnitude(scaled);
  (void)snprintf(buffer, size, "%s:%c%lu.%01lu%s",
                 label,
                 (scaled < 0) ? '-' : '+',
                 (unsigned long)(magnitude / 10U),
                 (unsigned long)(magnitude % 10U),
                 unit);
}

static void App_DrawDisplay(void)
{
  App_DisplaySnapshot snapshot;
  App_DisplaySnapshot diagnosticSnapshot;
  uint8_t faultSnapshotValid;
  char line[APP_DISPLAY_LINE_SIZE];
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  snapshot = s_displaySnapshot;
  diagnosticSnapshot = s_faultSnapshot;
  faultSnapshotValid = s_faultSnapshotValid;
  if (primask == 0U)
  {
    __enable_irq();
  }

  (void)OLEDGFX_Clear();
  (void)snprintf(line, sizeof(line), "S:%s P:%c F:%u",
                 (snapshot.appFault != APP_FAULT_NONE)
                   ? "FATAL" : App_StateText(snapshot.state),
                 App_PllText(snapshot.pllLock),
                 (unsigned int)((snapshot.appFault != APP_FAULT_NONE)
                   ? snapshot.appFault : snapshot.pfcFault));
  OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, line, OLEDGFX_Clip);

  if ((s_displayPage != 0U) &&
      (snapshot.pfcFault == PFC_FAULT_PLL))
  {
    (void)snprintf(line, sizeof(line), "PLL:%u NCO:%u",
                   (unsigned int)diagnosticSnapshot.pllState,
                   (unsigned int)diagnosticSnapshot.ncoState);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);

    (void)snprintf(line, sizeof(line), "F:%ld R:%ld Hz",
                   (long)App_ScaleFloat(diagnosticSnapshot.pllFrequency, 1.0f),
                   (long)App_ScaleFloat(
                     diagnosticSnapshot.pllRequestedFrequency, 1.0f));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, line, OLEDGFX_Clip);

    (void)snprintf(line, sizeof(line), "E:%ld Pk:%ldmV",
                   (long)App_ScaleFloat(
                     diagnosticSnapshot.pllPhaseError, 1000.0f),
                   (long)App_ScaleFloat(
                     diagnosticSnapshot.pllPeakVoltage, 1000.0f));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, line, OLEDGFX_Clip);
  }
  else if ((s_displayPage != 0U) &&
           (snapshot.pfcFault != PFC_FAULT_NONE) &&
           (faultSnapshotValid != 0U))
  {
    (void)snprintf(line, sizeof(line), "Snap Vin:%lddV",
                   (long)App_ScaleFloat(
                     diagnosticSnapshot.gridVoltage, 10.0f));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);

    (void)snprintf(line, sizeof(line), "I:%lddA B:%lddV",
                   (long)App_ScaleFloat(
                     diagnosticSnapshot.gridCurrent, 10.0f),
                   (long)App_ScaleFloat(
                     diagnosticSnapshot.busVoltage, 10.0f));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, line, OLEDGFX_Clip);

    (void)snprintf(line, sizeof(line), "RawI:%u DA:%lu%%",
                   (unsigned int)diagnosticSnapshot.gridCurrentRaw,
                   (unsigned long)App_Magnitude(
                     App_ScaleFloat(diagnosticSnapshot.leftDuty, 100.0f)));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, line, OLEDGFX_Clip);
  }
  else if (s_displayPage == 0U)
  {
    App_FormatDeci(line, sizeof(line), "Vin", snapshot.gridVoltage, "V");
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);
    App_FormatDeci(line, sizeof(line), "Iin", snapshot.gridCurrent, "A");
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, line, OLEDGFX_Clip);
    App_FormatDeci(line, sizeof(line), "Bus", snapshot.busVoltage, "V");
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, line, OLEDGFX_Clip);
  }
  else
  {
    (void)snprintf(line, sizeof(line), "T:24.0V I:3.0A");
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2, line, OLEDGFX_Clip);

    {
      int32_t pllFrequencyCenti =
        App_ScaleFloat(snapshot.pllFrequency, 100.0f);
      uint32_t pllFrequencyMagnitude =
        App_Magnitude(pllFrequencyCenti);
      const char *pllLockText =
        (snapshot.pllLock == PLL_LOCKED) ? "LOCK" :
        ((snapshot.pllLock == PLL_NO_SIGNAL) ? "NOSIG" : "UNLK");

      (void)snprintf(line, sizeof(line), "PLL:%s %s%lu.%02luHz",
                     pllLockText,
                     (pllFrequencyCenti < 0) ? "-" : "",
                     (unsigned long)(pllFrequencyMagnitude / 100U),
                     (unsigned long)(pllFrequencyMagnitude % 100U));
    }
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3, line, OLEDGFX_Clip);

    (void)snprintf(line, sizeof(line), "DA:%lu%% DB:%lu%%",
                   (unsigned long)App_Magnitude(
                     App_ScaleFloat(snapshot.leftDuty, 100.0f)),
                   (unsigned long)App_Magnitude(
                     App_ScaleFloat(snapshot.rightDuty, 100.0f)));
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4, line, OLEDGFX_Clip);
  }

  (void)OLEDGFX_Submit();
}

static void App_ServiceDisplay(void)
{
  uint32_t now;

  if (s_oledAvailable == 0U)
  {
    return;
  }

  now = HAL_GetTick();
  if ((s_displayRefreshRequested == 0U) &&
      ((now - s_lastDisplayTick) < APP_DISPLAY_PERIOD_MS))
  {
    return;
  }

  s_displayRefreshRequested = 0U;
  s_lastDisplayTick = now;
  App_DrawDisplay();
}

static void App_ServiceSerialErrors(void)
{
  serial_event_mask_t events;
  serial_status_t recoveryStatus;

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
    serial_tx_error_mask_t errors = serial_stream_take_tx_errors();

    recoveryStatus = SERIAL_STATUS_OK;
    if (serial_stream_get_tx_state() == SERIAL_TX_STATE_FAULT)
    {
      recoveryStatus = serial_stream_recover_tx();
    }
    App_QueueSerialReport(APP_REPORT_SERIAL_TX_FAULT, errors,
                          recoveryStatus);
  }
  if ((events & SERIAL_EVENT_RX_ERROR) != 0U)
  {
    serial_rx_error_mask_t errors = serial_stream_take_rx_errors();

    recoveryStatus = SERIAL_STATUS_OK;
    if (serial_stream_get_rx_state() == SERIAL_RX_STATE_FAULT)
    {
      recoveryStatus = serial_stream_recover_rx();
    }
    App_QueueSerialReport(APP_REPORT_SERIAL_RX_FAULT, errors,
                          recoveryStatus);
  }
}

static void App_ServiceSerial(void)
{
  App_ReportCode report;
  PFC_FaultCodeTypeDef pfcFault;
  App_DisplaySnapshot snapshot;
  uint32_t serialErrors;
  serial_status_t serialRecoveryStatus;
  int length;
  uint32_t primask;

  App_ServiceSerialErrors();

  primask = __get_PRIMASK();
  __disable_irq();
  if (s_resendRequested != 0U)
  {
    if (s_lastReportValid == 0U)
    {
      s_resendRequested = 0U;
    }
    else if (s_reportPending == 0U)
    {
      s_reportCode = s_lastReportCode;
      s_reportPfcFault = s_lastReportPfcFault;
      s_reportSerialErrors = s_lastReportSerialErrors;
      s_reportSerialRecoveryStatus = s_lastReportSerialRecoveryStatus;
      s_reportSnapshot = s_lastReportSnapshot;
      __DMB();
      s_reportPending = 1U;
      s_resendRequested = 0U;
    }
  }
  if (primask == 0U)
  {
    __enable_irq();
  }

  if ((s_serialAvailable == 0U) || (s_reportPending == 0U))
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  report = s_reportCode;
  pfcFault = s_reportPfcFault;
  serialErrors = s_reportSerialErrors;
  serialRecoveryStatus = s_reportSerialRecoveryStatus;
  snapshot = s_reportSnapshot;
  if (primask == 0U)
  {
    __enable_irq();
  }

  if (report == APP_REPORT_SERIAL_TX_FAULT)
  {
    length = snprintf(
      s_serialReport, sizeof(s_serialReport),
      "SERIAL TX ERROR flags=0x%08lX dma_start=%u dma=%u uart=%u "
      "recovery=%u internal=%u recover_status=%u\r\n",
      (unsigned long)serialErrors,
      (unsigned int)((serialErrors & SERIAL_TX_ERROR_DMA_START) != 0U),
      (unsigned int)((serialErrors & SERIAL_TX_ERROR_DMA) != 0U),
      (unsigned int)((serialErrors & SERIAL_TX_ERROR_UART) != 0U),
      (unsigned int)((serialErrors & SERIAL_TX_ERROR_RECOVERY) != 0U),
      (unsigned int)((serialErrors & SERIAL_TX_ERROR_INTERNAL) != 0U),
      (unsigned int)serialRecoveryStatus);
  }
  else if (report == APP_REPORT_SERIAL_RX_FAULT)
  {
    length = snprintf(
      s_serialReport, sizeof(s_serialReport),
      "SERIAL RX ERROR flags=0x%08lX overrun=%u frame=%u noise=%u "
      "parity=%u dma_start=%u dma=%u dma_overrun=%u recovery=%u "
      "internal=%u recover_status=%u\r\n",
      (unsigned long)serialErrors,
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_UART_OVERRUN) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_UART_FRAME) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_UART_NOISE) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_UART_PARITY) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_DMA_START) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_DMA) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_DMA_OVERRUN) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_RECOVERY) != 0U),
      (unsigned int)((serialErrors & SERIAL_RX_ERROR_INTERNAL) != 0U),
      (unsigned int)serialRecoveryStatus);
  }
  else if (report == APP_REPORT_INIT_FAULT)
  {
    length = snprintf(
      s_serialReport, sizeof(s_serialReport),
      "PFC ERROR init=%u pll_lock=%u pll_state=%u nco_state=%u "
      "phase_mdeg=%ld freq_mHz=%ld requested_mHz=%ld phase_err_u=%ld "
      "iref_mA=%ld iref_peak_mA=%ld pwm=off\r\n",
      (unsigned int)s_appFault,
      (unsigned int)snapshot.pllLock,
      (unsigned int)snapshot.pllState,
      (unsigned int)snapshot.ncoState,
      (long)App_PhaseQ31ToMilliDegrees(snapshot.pllPhaseQ31),
      (long)App_ScaleFloat(snapshot.pllFrequency, 1000.0f),
      (long)App_ScaleFloat(snapshot.pllRequestedFrequency, 1000.0f),
      (long)App_ScaleFloat(snapshot.pllPhaseError, 1000000.0f),
      (long)App_ScaleFloat(snapshot.currentReference, 1000.0f),
      (long)App_ScaleFloat(
        snapshot.currentAmplitudeReference, 1000.0f));
  }
  else if (report == APP_REPORT_PFC_FAULT)
  {
    if (pfcFault == PFC_FAULT_PLL)
    {
      length = snprintf(
        s_serialReport,
        sizeof(s_serialReport),
        "PFC ERROR fault=3 pll_lock=%u pll_state=%u nco_state=%u "
        "phase_mdeg=%ld freq_mHz=%ld requested_mHz=%ld phase_err_u=%ld "
        "peak_mV=%ld dc_mV=%ld integral_milli=%ld vin_dV=%ld raw_v=%u "
        "raw_i=%u raw_bus=%u iref_mA=%ld iref_peak_mA=%ld "
        "duty_a_ppm=%ld duty_b_ppm=%ld pwm=off\r\n",
        (unsigned int)snapshot.pllLock,
        (unsigned int)snapshot.pllState,
        (unsigned int)snapshot.ncoState,
        (long)App_PhaseQ31ToMilliDegrees(snapshot.pllPhaseQ31),
        (long)App_ScaleFloat(snapshot.pllFrequency, 1000.0f),
        (long)App_ScaleFloat(snapshot.pllRequestedFrequency, 1000.0f),
        (long)App_ScaleFloat(snapshot.pllPhaseError, 1000000.0f),
        (long)App_ScaleFloat(snapshot.pllPeakVoltage, 1000.0f),
        (long)App_ScaleFloat(snapshot.pllDcVoltage, 1000.0f),
        (long)App_ScaleFloat(snapshot.pllIntegral, 1000.0f),
        (long)App_ScaleFloat(snapshot.gridVoltage, 10.0f),
        (unsigned int)snapshot.gridVoltageRaw,
        (unsigned int)snapshot.gridCurrentRaw,
        (unsigned int)snapshot.busVoltageRaw,
        (long)App_ScaleFloat(snapshot.currentReference, 1000.0f),
        (long)App_ScaleFloat(
          snapshot.currentAmplitudeReference, 1000.0f),
        (long)App_ScaleFloat(snapshot.leftDuty, 1000000.0f),
        (long)App_ScaleFloat(snapshot.rightDuty, 1000000.0f));
    }
    else
    {
      length = snprintf(
        s_serialReport,
        sizeof(s_serialReport),
        "PFC ERROR fault=%u pll_lock=%u pll_state=%u nco_state=%u "
        "phase_mdeg=%ld freq_mHz=%ld requested_mHz=%ld phase_err_u=%ld "
        "vin_dV=%ld iin_dA=%ld bus_dV=%ld raw_v=%u raw_i=%u raw_bus=%u "
        "iref_mA=%ld iref_peak_mA=%ld duty_a_ppm=%ld duty_b_ppm=%ld "
        "pwm=off\r\n",
        (unsigned int)pfcFault,
        (unsigned int)snapshot.pllLock,
        (unsigned int)snapshot.pllState,
        (unsigned int)snapshot.ncoState,
        (long)App_PhaseQ31ToMilliDegrees(snapshot.pllPhaseQ31),
        (long)App_ScaleFloat(snapshot.pllFrequency, 1000.0f),
        (long)App_ScaleFloat(snapshot.pllRequestedFrequency, 1000.0f),
        (long)App_ScaleFloat(snapshot.pllPhaseError, 1000000.0f),
        (long)App_ScaleFloat(snapshot.gridVoltage, 10.0f),
        (long)App_ScaleFloat(snapshot.gridCurrent, 10.0f),
        (long)App_ScaleFloat(snapshot.busVoltage, 10.0f),
        (unsigned int)snapshot.gridVoltageRaw,
        (unsigned int)snapshot.gridCurrentRaw,
        (unsigned int)snapshot.busVoltageRaw,
        (long)App_ScaleFloat(snapshot.currentReference, 1000.0f),
        (long)App_ScaleFloat(
          snapshot.currentAmplitudeReference, 1000.0f),
        (long)App_ScaleFloat(snapshot.leftDuty, 1000000.0f),
        (long)App_ScaleFloat(snapshot.rightDuty, 1000000.0f));
    }
  }
  else
  {
    length = snprintf(
      s_serialReport, sizeof(s_serialReport),
      "PFC ERROR event=%u fault=%u pll_lock=%u pll_state=%u nco_state=%u "
      "phase_mdeg=%ld freq_mHz=%ld requested_mHz=%ld phase_err_u=%ld "
      "iref_mA=%ld iref_peak_mA=%ld pwm=off\r\n",
      (unsigned int)report,
      (unsigned int)pfcFault,
      (unsigned int)snapshot.pllLock,
      (unsigned int)snapshot.pllState,
      (unsigned int)snapshot.ncoState,
      (long)App_PhaseQ31ToMilliDegrees(snapshot.pllPhaseQ31),
      (long)App_ScaleFloat(snapshot.pllFrequency, 1000.0f),
      (long)App_ScaleFloat(snapshot.pllRequestedFrequency, 1000.0f),
      (long)App_ScaleFloat(snapshot.pllPhaseError, 1000000.0f),
      (long)App_ScaleFloat(snapshot.currentReference, 1000.0f),
      (long)App_ScaleFloat(
        snapshot.currentAmplitudeReference, 1000.0f));
  }

  if ((length > 0) && ((size_t)length < sizeof(s_serialReport)) &&
      (serial_stream_try_write(s_serialReport, (size_t)length) == SERIAL_STATUS_OK))
  {
    primask = __get_PRIMASK();
    __disable_irq();
    if (s_reportCode == report)
    {
      s_reportPending = 0U;
      s_reportCode = APP_REPORT_NONE;
    }
    if (primask == 0U)
    {
      __enable_irq();
    }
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
  s_displayPage ^= 1U;
  s_displayRefreshRequested = 1U;
}

void pfcApp_Run(void)
{
  PID_InitTypeDef pllPid = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_PFC_PLL_GAIN,
      .zero = APP_PFC_PLL_ZERO_HZ,
      .triggerFrequency = APP_PFC_CONTROL_FREQUENCY_U32,
    },
  };
  PID_InitTypeDef busVoltagePid = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_PFC_BUS_VOLTAGE_GAIN,
      .zero = APP_PFC_BUS_VOLTAGE_ZERO_HZ,
      .triggerFrequency = APP_PFC_CONTROL_FREQUENCY_U32,
    },
  };
  PID_InitTypeDef gridCurrentPid = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_PFC_GRID_CURRENT_GAIN,
      .zero = APP_PFC_GRID_CURRENT_ZERO_HZ,
      .triggerFrequency = APP_PFC_CONTROL_FREQUENCY_U32,
    },
  };
  NCO_InitTypeDef nco = {
    .triggerFrequency = APP_PFC_CONTROL_FREQUENCY_U32,
    .initialFrequency = APP_PFC_LINE_FREQUENCY_HZ,
    .initialRad = 0.0f,
  };
  PLL_InitTypeDef pll = {
    .LoopFilterInit = &pllPid,
    .NCOInit = &nco,
    .triggerFrequency = APP_PFC_CONTROL_FREQUENCY_HZ,
  };
  PFC_ConfigTypeDef config = {
    .BusOverVoltageThreshold = APP_PFC_BUS_OVERVOLTAGE_V,
    .GridOverCurrentThreshold = APP_PFC_GRID_OVERCURRENT_A,
    .MinHighFrequencyDuty = APP_PFC_MIN_HIGH_FREQUENCY_DUTY,
    .MaxHighFrequencyDuty = APP_PFC_MAX_HIGH_FREQUENCY_DUTY,
    .ZeroCrossingDeadband = APP_PFC_ZERO_CROSSING_DEADBAND,
  };
  PFC_InitTypeDef init = {
    .PLLInit = &pll,
    .BusVoltagePIDInit = &busVoltagePid,
    .GridCurrentPIDInit = &gridCurrentPid,
    .Config = &config,
    .TriggerFrequency = APP_PFC_CONTROL_FREQUENCY_HZ,
  };

  if (serial_stream_init(&huart1) == SERIAL_STATUS_OK)
  {
    if (serial_stream_start() == SERIAL_STATUS_OK)
    {
      s_serialAvailable = 1U;
    }
    else
    {
      App_LatchFault(APP_FAULT_SERIAL_START);
    }
  }
  else
  {
    App_LatchFault(APP_FAULT_SERIAL_INIT);
  }

  if (OLEDGFX_Init() == OLEDGFX_OK)
  {
    s_oledAvailable = 1U;
  }
  else
  {
    App_LatchFault(APP_FAULT_OLED_INIT);
  }

  if (Sample_Init() != SAMPLE_OK)
  {
    App_LatchFault(APP_FAULT_SAMPLE_INIT);
  }
  if (PWM_Init(PWM_TIMERA) != HAL_OK)
  {
    App_LatchFault(APP_FAULT_PWM_A_INIT);
  }
  if (PWM_Init(PWM_TIMERB) != HAL_OK)
  {
    App_LatchFault(APP_FAULT_PWM_B_INIT);
  }
  if (PWM_Init(PWM_TIMERF) != HAL_OK)
  {
    App_LatchFault(APP_FAULT_PWM_F_INIT);
  }
  else
  {
    PWM_SetCompareRaw(PWM_TIMERF, 0U);
    PWM_Start(PWM_TIMERF);
  }
  App_DisableAllPwm();

  if ((s_appFault == APP_FAULT_NONE) &&
      (VOLOOP_PFC_Init(&s_pfc, &init) != VOLOOP_OK))
  {
    App_LatchFault(APP_FAULT_PFC_INIT);
  }
  if ((s_appFault == APP_FAULT_NONE) &&
      (VOLOOP_PFC_SetValue(&s_pfc,
                           APP_PFC_TARGET_BUS_VOLTAGE_V,
                           APP_PFC_MAX_GRID_CURRENT_A) != VOLOOP_OK))
  {
    App_LatchFault(APP_FAULT_PFC_SET_VALUE);
  }

  AnalogOutput_Init();
  App_UpdateModulationDac();
  App_UpdateDisplaySnapshot(NULL, NULL);
  Scheduler_Init();
  if (s_appFault == APP_FAULT_NONE)
  {
    s_controlReady = 1U;
  }

  while (1)
  {
    App_ServiceSerial();
    App_ServiceDisplay();
  }
}

void App_HRTIM_RepetitionEventCallback(void)
{
  static uint32_t controlDivider = 0U;
  PFC_InputTypeDef input;
  PFC_OutputTypeDef output = { 0 };
  VOLOOP_StatusTypeDef status;
  PFC_FaultCodeTypeDef fault;

  if (s_controlReady == 0U)
  {
    App_DisableAllPwm();
    return;
  }

  controlDivider++;
  if (controlDivider < APP_PFC_CONTROL_DIVIDER)
  {
    return;
  }
  controlDivider = 0U;

  App_HandleControlRequests();

  input.GridVoltage = Sample_GetTheoreticalVoltage(Sample_CH1);
  input.GridCurrent =
    APP_PFC_GRID_CURRENT_POLARITY * Sample_GetTheoreticalCurrent(Sample_CH2);
  input.BusVoltage = Sample_GetTheoreticalVoltage(Sample_CH15);

  (void)App_UpdateLinePresence(input.GridVoltage);
  if (VOLOOP_PFC_GetState(&s_pfc) == PFC_ERROR)
  {
    App_UpdateModulationDac();
    App_DisableAllPwm();
    App_UpdateDisplaySnapshot(&input, NULL);
    return;
  }

  if (s_linePresent == 0U)
  {
    PFC_StateTypeDef state = VOLOOP_PFC_GetState(&s_pfc);

    if ((state == PFC_WAIT_PLL) || (state == PFC_RUNNING) ||
        (state == PFC_CURRENT_LIMIT))
    {
      if (VOLOOP_PFC_Stop(&s_pfc) != VOLOOP_OK)
      {
        App_QueueReport(APP_REPORT_STOP_FAILED,
                        VOLOOP_PFC_GetFaultCode(&s_pfc));
      }
    }
    App_UpdateModulationDac();
    App_DisableAllPwm();
    App_UpdateDisplaySnapshot(&input, NULL);
    return;
  }

  status = VOLOOP_PFC_Sync(&s_pfc, &input, &output);
  if (status == VOLOOP_OK)
  {
    s_lastCurrentReference = s_pfc.CurrentReference;
    s_lastCurrentAmplitudeReference = s_pfc.CurrentAmplitudeReference;
  }
  App_UpdateModulationDac();
  App_UpdateDisplaySnapshot(&input, &output);

  if (status != VOLOOP_OK)
  {
    App_DisableAllPwm();
    fault = VOLOOP_PFC_GetFaultCode(&s_pfc);
    if (fault != PFC_FAULT_NONE)
    {
      App_CaptureFaultSnapshot();
      App_QueueReport(APP_REPORT_PFC_FAULT, fault);
    }
    else
    {
      s_appFault = APP_FAULT_PFC_SYNC;
      App_QueueReport(APP_REPORT_INIT_FAULT, PFC_FAULT_NONE);
      s_controlReady = 0U;
    }
    s_displayRefreshRequested = 1U;
    return;
  }

  if (App_ApplyPfcOutput(&output) == 0U)
  {
    App_DisableAllPwm();
    s_appFault = APP_FAULT_INVALID_OUTPUT;
    s_controlReady = 0U;
    App_QueueReport(APP_REPORT_INIT_FAULT, PFC_FAULT_NONE);
    s_displayRefreshRequested = 1U;
  }
}
