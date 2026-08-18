#include "app.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "PWM.h"
#include "analogOutput.h"
#include "buttonAndLED.h"
#include "encoder.h"
#include "main.h"
#include "oledgfx.h"
#include "sample.h"
#include "serial_stream.h"
#include "usart.h"
#include "voloop_3phOffInv.h"
#include "voloop_pfc.h"
#include "voloop_pid.h"

/* Shared scheduling and diagnostics. */
#define APP_CONTROL_FREQUENCY_HZ_U32              (5000U)
#define APP_CONTROL_FREQUENCY_HZ                  (5000.0f)
#define APP_DISPLAY_PERIOD_MS                     (200U)
#define APP_DISPLAY_LINE_SIZE                     (40U)
#define APP_SERIAL_REPORT_SIZE                    (1024U)
#define APP_VALUE_TENTHS_SCALE                    (10.0f)
#define APP_FREQUENCY_MILLIHZ_SCALE               (1000.0f)
#define APP_DUTY_PPM_SCALE                        (1000000.0f)
#define APP_DUTY_ZERO_TOLERANCE                   (1.0e-6f)
#define APP_DAC_SIGNED_SCALE                       \
  (0.5f * (float)AnalogOutput_DACMaxRawValue)

/* PFC sampling and PWM routing. */
#define APP_PFC_GRID_VOLTAGE_CHANNEL              (Sample_CH1)
#define APP_PFC_GRID_CURRENT_CHANNEL              (Sample_CH7)
#define APP_PFC_BUS_VOLTAGE_CHANNEL               (Sample_CH12)
#define APP_PFC_LEFT_PWM_TIMER                    (PWM_TIMERE)
#define APP_PFC_RIGHT_PWM_TIMER                   (PWM_TIMERF)

/* PFC power-stage and controller parameters migrated from pfcapp.c. */
#define APP_PFC_LINE_FREQUENCY_HZ                 (50.0f)
#define APP_PFC_TARGET_BUS_VOLTAGE_V              (65.0f)
#define APP_PFC_MAX_GRID_CURRENT_A                (9.0f)
#define APP_PFC_BUS_OVERVOLTAGE_V                 (80.0f)
#define APP_PFC_GRID_OVERCURRENT_A                (9.1f)
#define APP_PFC_GRID_CURRENT_POLARITY             (-1.0f)
#define APP_PFC_MIN_HIGH_FREQUENCY_DUTY           (0.05f)
#define APP_PFC_MAX_HIGH_FREQUENCY_DUTY           (0.95f)
#define APP_PFC_ZERO_CROSSING_DEADBAND            (0.02f)
#define APP_PFC_SOFT_START_HEADROOM_V              (0.5f)
#define APP_PFC_SOFT_START_UPDATE_FREQUENCY_U32    (50U)
#define APP_PFC_SOFT_START_UPDATE_DIVIDER           \
  (APP_CONTROL_FREQUENCY_HZ_U32 /                   \
   APP_PFC_SOFT_START_UPDATE_FREQUENCY_U32)
#define APP_PFC_SOFT_START_SLEW_RATE_V_PER_S       (5.0f)
#define APP_PFC_SOFT_START_STEP_V                   \
  (APP_PFC_SOFT_START_SLEW_RATE_V_PER_S /           \
   (float)APP_PFC_SOFT_START_UPDATE_FREQUENCY_U32)
#define APP_PFC_LINE_DETECT_THRESHOLD_V           (1.0f)
#define APP_PFC_LINE_DETECT_WINDOW_SAMPLES        \
  (APP_CONTROL_FREQUENCY_HZ_U32 / 20U)
#define APP_PFC_PLL_GAIN                          (4.24f)
#define APP_PFC_PLL_ZERO_HZ                       (2.12f)
#define APP_PFC_BUS_VOLTAGE_GAIN       (0.0441f)
#define APP_PFC_BUS_VOLTAGE_ZERO_HZ    (0.9f)
#define APP_PFC_GRID_CURRENT_GAIN      (0.021f)
#define APP_PFC_GRID_CURRENT_ZERO_HZ   (150.0f)

/* Three-phase inverter sampling and PWM routing. */
#define APP_INV_BUS_VOLTAGE_CHANNEL               (Sample_CH12)
#define APP_INV_LINE_VOLTAGE_AB_CHANNEL           (Sample_CH2)
#define APP_INV_LINE_VOLTAGE_BC_CHANNEL           (Sample_CH8)
#define APP_INV_PHASE_A_CURRENT_CHANNEL            (Sample_CH3)
#define APP_INV_PHASE_B_CURRENT_CHANNEL            (Sample_CH9)
#define APP_INV_PHASE_A_PWM_TIMER                 (PWM_TIMERA)
#define APP_INV_PHASE_B_PWM_TIMER                 (PWM_TIMERB)
#define APP_INV_PHASE_C_PWM_TIMER                 (PWM_TIMERC)

/* Output-voltage correction: corrected voltage = K * reported voltage + B. */
#define APP_INV_VAB_CORRECTION_K                    (62.70f*1.00625f)
#define APP_INV_VAB_CORRECTION_X0_V                  (1.6633f)
#define APP_INV_VBC_CORRECTION_K                    (62.89f*1.00625f)
#define APP_INV_VBC_CORRECTION_X0_V                  (1.669f)

/* Three-phase inverter parameters migrated from threePhaseInv.c. */
#define APP_INV_PFC_INTERLOCK_ENABLED             (0U)
#define APP_INV_DEFAULT_FREQUENCY_HZ              (60.0f)
#define APP_INV_ALTERNATE_FREQUENCY_HZ            (30.0f)
#define APP_INV_INITIAL_PHASE_RAD                 (0.0f)
#define APP_INV_TARGET_LINE_VOLTAGE_RMS_V         (32.0f)
#define APP_INV_TARGET_LINE_VOLTAGE_RMS_MIN_V     (5.0f)
#define APP_INV_TARGET_LINE_VOLTAGE_RMS_MAX_V     (35.0f)
#define APP_INV_TARGET_LINE_VOLTAGE_RMS_STEP_V    (0.5f)
#define APP_INV_LINE_VOLTAGE_RMS_TO_PEAK          (1.41421356237f)
#define APP_INV_SOFT_START_UPDATE_FREQUENCY_U32   (50U)
#define APP_INV_SOFT_START_UPDATE_DIVIDER          \
  (APP_CONTROL_FREQUENCY_HZ_U32 /                  \
   APP_INV_SOFT_START_UPDATE_FREQUENCY_U32)
#define APP_INV_SOFT_START_SLEW_RATE_RMS_V_PER_S  (3.0f)
#define APP_INV_SOFT_START_STEP_RMS_V              \
  (APP_INV_SOFT_START_SLEW_RATE_RMS_V_PER_S /      \
   (float)APP_INV_SOFT_START_UPDATE_FREQUENCY_U32)
#define APP_INV_BUS_UNDERVOLTAGE_V                (5.0f)
#define APP_INV_BUS_OVERVOLTAGE_V                 (80.0f)
#define APP_INV_LINE_OVERVOLTAGE_V                (100.0f)
#define APP_INV_PHASE_OVERCURRENT_A               (4.0f)
#define APP_INV_VOLTAGE_PI_GAIN                   (0.278826f)
#define APP_INV_VOLTAGE_PI_ZERO_HZ                (11.62f)
#define APP_INV_CURRENT_PI_GAIN                   (0.160052f)
#define APP_INV_CURRENT_PI_ZERO_HZ                (5.0f)

/* Avoid inheriting the weak callback attribute from scheduler.h here. */
void Scheduler_Init(void);

typedef enum
{
  APP_SYSTEM_FAULT_NONE = 0U,
  APP_SYSTEM_FAULT_SERIAL_INIT = 1U,
  APP_SYSTEM_FAULT_SERIAL_START = 2U,
  APP_SYSTEM_FAULT_OLED_INIT = 3U,
  APP_SYSTEM_FAULT_SAMPLE_INIT = 4U
} App_SystemFaultCode;

typedef enum
{
  APP_PFC_SOFT_START_IDLE = 0U,
  APP_PFC_SOFT_START_RAMPING,
  APP_PFC_SOFT_START_COMPLETE
} App_PfcSoftStartState;

typedef enum
{
  APP_INV_SOFT_START_IDLE = 0U,
  APP_INV_SOFT_START_RAMPING,
  APP_INV_SOFT_START_COMPLETE
} App_InvSoftStartState;

typedef enum
{
  APP_DISPLAY_PAGE_STATUS = 0U,
  APP_DISPLAY_PAGE_SAMPLES
} App_DisplayPage;

typedef enum
{
  APP_SHUTDOWN_IDLE = 0U,
  APP_SHUTDOWN_PREPARE
} App_ShutdownState;

typedef enum
{
  APP_PFC_FAULT_NONE = 0U,
  APP_PFC_FAULT_PWM_E_INIT = 10U,
  APP_PFC_FAULT_PWM_F_INIT = 11U,
  APP_PFC_FAULT_INIT = 12U,
  APP_PFC_FAULT_SET_VALUE = 13U,
  APP_PFC_FAULT_START = 14U,
  APP_PFC_FAULT_STOP = 15U,
  APP_PFC_FAULT_CLEAR = 16U,
  APP_PFC_FAULT_SYNC = 17U,
  APP_PFC_FAULT_INVALID_OUTPUT = 18U
} App_PfcFaultCode;

typedef enum
{
  APP_INV_FAULT_NONE = 0U,
  APP_INV_FAULT_PWM_A_INIT = 20U,
  APP_INV_FAULT_PWM_B_INIT = 21U,
  APP_INV_FAULT_PWM_C_INIT = 22U,
  APP_INV_FAULT_INIT = 23U,
  APP_INV_FAULT_SET_VALUE = 24U,
  APP_INV_FAULT_SET_FREQUENCY = 25U,
  APP_INV_FAULT_START = 26U,
  APP_INV_FAULT_STOP = 27U,
  APP_INV_FAULT_CLEAR = 28U,
  APP_INV_FAULT_SYNC = 29U,
  APP_INV_FAULT_STATE = 30U,
  APP_INV_FAULT_INVALID_OUTPUT = 31U
} App_InvFaultCode;

typedef enum
{
  APP_EVENT_NONE = 0U,
  APP_EVENT_INIT,
  APP_EVENT_START,
  APP_EVENT_STOP,
  APP_EVENT_CLEAR,
  APP_EVENT_SYNC,
  APP_EVENT_OUTPUT,
  APP_EVENT_SET_VALUE,
  APP_EVENT_SET_FREQUENCY,
  APP_EVENT_STATE,
  APP_EVENT_SERIAL,
  APP_EVENT_SOFT_START
} App_EventCode;

typedef enum
{
  APP_REPORT_NONE = 0U,
  APP_REPORT_SYSTEM,
  APP_REPORT_PFC,
  APP_REPORT_INVERTER,
  APP_REPORT_SERIAL_TX,
  APP_REPORT_SERIAL_RX
} App_ReportCode;

typedef struct
{
  PFC_InputTypeDef input;
  PFC_OutputTypeDef output;
  PFC_StateTypeDef state;
  PFC_FaultCodeTypeDef libraryFault;
  PLL_LockStateTypeDef pllLock;
  PLL_StateTypeDef pllState;
  NCO_StateTypeDef ncoState;
  VOLOOP_StatusTypeDef status;
  App_EventCode event;
  App_PfcFaultCode appFault;
  App_PfcSoftStartState softStartState;
  float pllFrequency;
  float softStartReference;
  float currentReference;
  float currentAmplitudeReference;
  float modulation;
  uint16_t rawGridVoltage;
  uint16_t rawGridCurrent;
  uint16_t rawBusVoltage;
  uint8_t pwmEnabled;
} App_PfcSnapshot;

typedef struct
{
  ThreePhOffInv_InputTypeDef input;
  ThreePhOffInv_OutputTypeDef output;
  ThreePhOffInv_StateTypeDef state;
  ThreePhOffInv_FaultCodeTypeDef libraryFault;
  NCO_StateTypeDef ncoState;
  VOLOOP_StatusTypeDef status;
  App_EventCode event;
  App_InvFaultCode appFault;
  App_InvSoftStartState softStartState;
  float softStartReferenceRms;
  float targetLineVoltageRms;
  float frequency;
  int32_t phaseQ31;
  uint16_t rawBusVoltage;
  uint16_t rawLineVoltageAB;
  uint16_t rawLineVoltageBC;
  uint16_t rawPhaseCurrentA;
  uint16_t rawPhaseCurrentB;
  uint8_t pwmEnabled;
} App_InvSnapshot;

typedef struct
{
  App_ReportCode code;
  App_EventCode event;
  VOLOOP_StatusTypeDef status;
  App_SystemFaultCode systemFault;
  App_PfcSnapshot pfc;
  App_InvSnapshot inverter;
  uint32_t serialErrors;
  serial_status_t serialRecoveryStatus;
} App_ReportSnapshot;

static PFC_HandleTypeDef s_pfc;
static ThreePhOffInv_HandleTypeDef s_inverter;

static volatile App_SystemFaultCode s_systemFault = APP_SYSTEM_FAULT_NONE;
static volatile App_PfcFaultCode s_pfcAppFault = APP_PFC_FAULT_NONE;
static volatile App_InvFaultCode s_invAppFault = APP_INV_FAULT_NONE;
static volatile App_PfcSnapshot s_pfcSnapshot;
static volatile App_InvSnapshot s_invSnapshot;
static volatile App_ReportSnapshot s_reportSnapshot;

static volatile uint8_t s_sharedControlReady = 0U;
static volatile uint8_t s_pfcControlReady = 0U;
static volatile uint8_t s_invControlReady = 0U;
static volatile uint8_t s_pfcLeftPwmEnabled = 0U;
static volatile uint8_t s_pfcRightPwmEnabled = 0U;
static volatile uint8_t s_invPwmEnabled = 0U;
static volatile uint8_t s_linePresent = 0U;
static volatile uint8_t s_pfcStartRequested = 0U;
static volatile uint8_t s_invStartRequested = 0U;
static volatile uint8_t s_stopClearRequested = 0U;
static volatile uint8_t s_frequencyToggleRequested = 0U;
static volatile int16_t s_encoderDelta = 0;
static volatile App_ShutdownState s_shutdownState =
  APP_SHUTDOWN_IDLE;
static volatile uint8_t s_displayRefreshRequested = 1U;
static volatile uint8_t s_reportPending = 0U;
static volatile App_DisplayPage s_displayPage = APP_DISPLAY_PAGE_STATUS;

static uint8_t s_serialAvailable = 0U;
static uint8_t s_oledAvailable = 0U;
static uint32_t s_lastDisplayTick = 0U;
static App_PfcSoftStartState s_pfcSoftStartState =
  APP_PFC_SOFT_START_IDLE;
static float s_pfcSoftStartInitialReference =
  APP_PFC_TARGET_BUS_VOLTAGE_V;
static float s_pfcSoftStartReference =
  APP_PFC_TARGET_BUS_VOLTAGE_V;
static uint32_t s_pfcSoftStartStep = 0U;
static uint32_t s_pfcSoftStartUpdateDivider = 0U;
static App_InvSoftStartState s_invSoftStartState =
  APP_INV_SOFT_START_IDLE;
static float s_invSoftStartReferenceRms = 0.0f;
static uint32_t s_invSoftStartUpdateDivider = 0U;
static volatile float s_targetLineVoltageRms =
  APP_INV_TARGET_LINE_VOLTAGE_RMS_V;
static volatile float s_targetOutputFrequency =
  APP_INV_DEFAULT_FREQUENCY_HZ;
static char s_serialReport[APP_SERIAL_REPORT_SIZE];

static void App_DisablePfcPwm(void);
static void App_DisableInverterPwm(void);
static void App_DisableAllPwm(void);
static void App_ResetPfcSoftStart(void);
static void App_ResetInvSoftStart(void);
static void App_UpdatePfcSnapshot(const PFC_InputTypeDef *input,
                                  const PFC_OutputTypeDef *output,
                                  VOLOOP_StatusTypeDef status,
                                  App_EventCode event);
static void App_UpdateInvSnapshot(const ThreePhOffInv_InputTypeDef *input,
                                  const ThreePhOffInv_OutputTypeDef *output,
                                  VOLOOP_StatusTypeDef status,
                                  App_EventCode event);

static int32_t App_ScaleFloat(float value, float scale)
{
  float scaled;

  if (!isfinite(value) || !isfinite(scale))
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

static uint32_t App_Magnitude(int32_t value)
{
  if (value < 0)
  {
    return (uint32_t)(-(value + 1)) + 1U;
  }
  return (uint32_t)value;
}

static float App_LineVoltageRmsToPeak(float lineVoltageRms)
{
  return lineVoltageRms * APP_INV_LINE_VOLTAGE_RMS_TO_PEAK;
}

static void App_FormatTenths(char *buffer, size_t size, float value)
{
  int32_t tenths = App_ScaleFloat(value, APP_VALUE_TENTHS_SCALE);
  uint32_t magnitude = App_Magnitude(tenths);

  (void)snprintf(buffer, size, "%s%lu.%01lu",
                 (tenths < 0) ? "-" : "",
                 (unsigned long)(magnitude / 10U),
                 (unsigned long)(magnitude % 10U));
}

static uint8_t App_IsPfcRuntimeFault(App_PfcFaultCode fault)
{
  return ((fault >= APP_PFC_FAULT_START) &&
          (fault <= APP_PFC_FAULT_INVALID_OUTPUT)) ? 1U : 0U;
}

static uint8_t App_IsInvRuntimeFault(App_InvFaultCode fault)
{
  return ((fault >= APP_INV_FAULT_SET_VALUE) &&
          (fault <= APP_INV_FAULT_INVALID_OUTPUT)) ? 1U : 0U;
}

static void App_DisablePfcPwm(void)
{
  PWM_Stop(APP_PFC_LEFT_PWM_TIMER);
  PWM_Stop(APP_PFC_RIGHT_PWM_TIMER);
  s_pfcLeftPwmEnabled = 0U;
  s_pfcRightPwmEnabled = 0U;
}

static void App_DisableInverterPwm(void)
{
  PWM_Stop(APP_INV_PHASE_A_PWM_TIMER);
  PWM_Stop(APP_INV_PHASE_B_PWM_TIMER);
  PWM_Stop(APP_INV_PHASE_C_PWM_TIMER);
  s_invPwmEnabled = 0U;
}

static void App_DisableAllPwm(void)
{
  App_DisablePfcPwm();
  App_DisableInverterPwm();
}

static uint8_t App_HasActivePowerFault(void)
{
  if ((s_systemFault != APP_SYSTEM_FAULT_NONE) ||
      (s_pfcAppFault != APP_PFC_FAULT_NONE) ||
      (s_invAppFault != APP_INV_FAULT_NONE))
  {
    return 1U;
  }

  if ((s_pfcControlReady != 0U) &&
      (VOLOOP_PFC_GetFaultCode(&s_pfc) != PFC_FAULT_NONE))
  {
    return 1U;
  }

  if ((s_invControlReady != 0U) &&
      (VOLOOP_3phOffInv_GetFaultCode(&s_inverter) !=
       THREEPHOFFINV_FAULT_NONE))
  {
    return 1U;
  }

  return 0U;
}

static void App_ClearPfcOutputSnapshot(void)
{
  s_pfcSnapshot.output.LeftLegPwmState = VOLOOP_PWM_DISABLED;
  s_pfcSnapshot.output.RightLegPwmState = VOLOOP_PWM_DISABLED;
  s_pfcSnapshot.output.LeftLegDuty = 0.0f;
  s_pfcSnapshot.output.RightLegDuty = 0.0f;
}

static void App_ClearInvOutputSnapshot(void)
{
  s_invSnapshot.output.PhaseAPwmState = VOLOOP_PWM_DISABLED;
  s_invSnapshot.output.PhaseBPwmState = VOLOOP_PWM_DISABLED;
  s_invSnapshot.output.PhaseCPwmState = VOLOOP_PWM_DISABLED;
  s_invSnapshot.output.PhaseADuty = 0.0f;
  s_invSnapshot.output.PhaseBDuty = 0.0f;
  s_invSnapshot.output.PhaseCDuty = 0.0f;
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

static void App_QueueReport(App_ReportCode code, App_EventCode event,
                            VOLOOP_StatusTypeDef status, uint32_t serialErrors,
                            serial_status_t serialRecoveryStatus)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if ((s_reportPending == 0U) ||
      ((((s_reportSnapshot.code == APP_REPORT_SERIAL_TX) ||
         (s_reportSnapshot.code == APP_REPORT_SERIAL_RX))) &&
       (code != APP_REPORT_SERIAL_TX) &&
       (code != APP_REPORT_SERIAL_RX)))
  {
    s_reportSnapshot.code = code;
    s_reportSnapshot.event = event;
    s_reportSnapshot.status = status;
    s_reportSnapshot.serialErrors = serialErrors;
    s_reportSnapshot.serialRecoveryStatus = serialRecoveryStatus;
  }
  s_reportSnapshot.systemFault = s_systemFault;
  s_reportSnapshot.pfc = s_pfcSnapshot;
  s_reportSnapshot.inverter = s_invSnapshot;
  __DMB();
  s_reportPending = 1U;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static void App_LatchSystemFault(App_SystemFaultCode fault)
{
  if (s_systemFault == APP_SYSTEM_FAULT_NONE)
  {
    s_systemFault = fault;
    App_DisableAllPwm();
    App_QueueReport(APP_REPORT_SYSTEM, APP_EVENT_INIT, VOLOOP_ERROR,
                    0U, SERIAL_STATUS_OK);
  }
  s_displayRefreshRequested = 1U;
}

static void App_LatchPfcFault(App_PfcFaultCode fault, App_EventCode event,
                              VOLOOP_StatusTypeDef status)
{
  App_DisableAllPwm();
  App_ResetPfcSoftStart();
  if (s_pfcAppFault == APP_PFC_FAULT_NONE)
  {
    s_pfcAppFault = fault;
  }
  App_UpdatePfcSnapshot(NULL, NULL, status, event);
  App_QueueReport(APP_REPORT_PFC, event, status, 0U, SERIAL_STATUS_OK);
  s_displayRefreshRequested = 1U;
}

static void App_LatchInvFault(App_InvFaultCode fault, App_EventCode event,
                              VOLOOP_StatusTypeDef status)
{
  App_DisableAllPwm();
  App_ResetInvSoftStart();
  if (s_invAppFault == APP_INV_FAULT_NONE)
  {
    s_invAppFault = fault;
  }
  App_UpdateInvSnapshot(NULL, NULL, status, event);
  App_QueueReport(APP_REPORT_INVERTER, event, status, 0U, SERIAL_STATUS_OK);
  s_displayRefreshRequested = 1U;
}

static uint8_t App_IsPfcDutyValid(float duty)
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

static void App_SetPfcLegDuty(PWM_TimerIdTypeDef timer, float duty)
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
    App_DisablePfcPwm();
    return 0U;
  }

  if ((output->LeftLegPwmState == VOLOOP_PWM_DISABLED) &&
      (output->RightLegPwmState == VOLOOP_PWM_DISABLED))
  {
    App_DisablePfcPwm();
    return 1U;
  }

  if ((output->LeftLegPwmState != VOLOOP_PWM_ENABLE) ||
      (output->RightLegPwmState != VOLOOP_PWM_ENABLE) ||
      (App_IsPfcDutyValid(output->LeftLegDuty) == 0U) ||
      (App_IsPfcDutyValid(output->RightLegDuty) == 0U))
  {
    App_DisablePfcPwm();
    return 0U;
  }

  App_SetPfcLegDuty(APP_PFC_LEFT_PWM_TIMER, output->LeftLegDuty);
  App_SetPfcLegDuty(APP_PFC_RIGHT_PWM_TIMER, output->RightLegDuty);
  if (s_pfcLeftPwmEnabled == 0U)
  {
    PWM_Start(APP_PFC_LEFT_PWM_TIMER);
    s_pfcLeftPwmEnabled = 1U;
  }
  if (s_pfcRightPwmEnabled == 0U)
  {
    PWM_Start(APP_PFC_RIGHT_PWM_TIMER);
    s_pfcRightPwmEnabled = 1U;
  }

  return 1U;
}

static uint8_t App_IsInvDutyValid(float duty)
{
  return (isfinite(duty) && (duty >= 0.0f) && (duty <= 1.0f)) ? 1U : 0U;
}

static uint8_t App_ApplyInvOutput(const ThreePhOffInv_OutputTypeDef *output)
{
  uint8_t allDisabled;
  uint8_t allEnabled;

  if (output == NULL)
  {
    App_DisableInverterPwm();
    return 0U;
  }

  allDisabled =
    ((output->PhaseAPwmState == VOLOOP_PWM_DISABLED) &&
     (output->PhaseBPwmState == VOLOOP_PWM_DISABLED) &&
     (output->PhaseCPwmState == VOLOOP_PWM_DISABLED)) ? 1U : 0U;
  if (allDisabled != 0U)
  {
    App_DisableInverterPwm();
    return 1U;
  }

  allEnabled =
    ((output->PhaseAPwmState == VOLOOP_PWM_ENABLE) &&
     (output->PhaseBPwmState == VOLOOP_PWM_ENABLE) &&
     (output->PhaseCPwmState == VOLOOP_PWM_ENABLE)) ? 1U : 0U;
  if ((allEnabled == 0U) ||
      (App_IsInvDutyValid(output->PhaseADuty) == 0U) ||
      (App_IsInvDutyValid(output->PhaseBDuty) == 0U) ||
      (App_IsInvDutyValid(output->PhaseCDuty) == 0U))
  {
    App_DisableInverterPwm();
    return 0U;
  }

  PWM_SetDutyCycle(APP_INV_PHASE_A_PWM_TIMER, output->PhaseADuty);
  PWM_SetDutyCycle(APP_INV_PHASE_B_PWM_TIMER, output->PhaseBDuty);
  PWM_SetDutyCycle(APP_INV_PHASE_C_PWM_TIMER, output->PhaseCDuty);
  if (s_invPwmEnabled == 0U)
  {
    PWM_Start(APP_INV_PHASE_A_PWM_TIMER);
    PWM_Start(APP_INV_PHASE_B_PWM_TIMER);
    PWM_Start(APP_INV_PHASE_C_PWM_TIMER);
    s_invPwmEnabled = 1U;
  }

  return 1U;
}

static uint8_t App_UpdateLinePresence(float gridVoltage)
{
  static uint32_t positiveAge =
    APP_PFC_LINE_DETECT_WINDOW_SAMPLES + 1U;
  static uint32_t negativeAge =
    APP_PFC_LINE_DETECT_WINDOW_SAMPLES + 1U;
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

static void App_ReadPfcInput(PFC_InputTypeDef *input)
{
  input->GridVoltage =
    Sample_GetTheoreticalVoltage(APP_PFC_GRID_VOLTAGE_CHANNEL);
  input->GridCurrent =
    APP_PFC_GRID_CURRENT_POLARITY *
    Sample_GetTheoreticalCurrent10mOhm(APP_PFC_GRID_CURRENT_CHANNEL);
  input->BusVoltage =
    Sample_GetTheoreticalVoltage(APP_PFC_BUS_VOLTAGE_CHANNEL);
}

static float App_CorrectOutputVoltageVab()
{
  return APP_INV_VAB_CORRECTION_K*(Sample_GetPinVoltage(APP_INV_LINE_VOLTAGE_AB_CHANNEL) - APP_INV_VAB_CORRECTION_X0_V);
}

static float App_CorrectOutputVoltageVbc()
{
  return APP_INV_VBC_CORRECTION_K*(Sample_GetPinVoltage(APP_INV_LINE_VOLTAGE_BC_CHANNEL) - APP_INV_VBC_CORRECTION_X0_V);
}

static void App_ReadInvInput(ThreePhOffInv_InputTypeDef *input)
{
  float phaseCurrentA =
    Sample_GetTheoreticalCurrent10mOhm(
      APP_INV_PHASE_A_CURRENT_CHANNEL);
  float phaseCurrentB =
    Sample_GetTheoreticalCurrent(APP_INV_PHASE_B_CURRENT_CHANNEL);

  input->BusVoltage =
    Sample_GetTheoreticalVoltage(APP_INV_BUS_VOLTAGE_CHANNEL);
  input->LineVoltageAB = App_CorrectOutputVoltageVab();
  input->LineVoltageBC = App_CorrectOutputVoltageVbc();
  input->PhaseCurrentA = phaseCurrentA;
  input->PhaseCurrentC = -(phaseCurrentA + phaseCurrentB);
}

static void App_UpdatePfcSnapshot(const PFC_InputTypeDef *input,
                                  const PFC_OutputTypeDef *output,
                                  VOLOOP_StatusTypeDef status,
                                  App_EventCode event)
{
  if (input != NULL)
  {
    s_pfcSnapshot.input = *input;
  }
  if (output != NULL)
  {
    s_pfcSnapshot.output = *output;
  }

  s_pfcSnapshot.state = VOLOOP_PFC_GetState(&s_pfc);
  s_pfcSnapshot.libraryFault = VOLOOP_PFC_GetFaultCode(&s_pfc);
  s_pfcSnapshot.pllLock = VOLOOP_PFC_GetPLLLockState(&s_pfc);
  if (s_linePresent == 0U)
  {
    s_pfcSnapshot.pllLock = PLL_NO_SIGNAL;
  }
  s_pfcSnapshot.pllState = s_pfc.PLL.State;
  s_pfcSnapshot.ncoState = s_pfc.PLL.NCO.State;
  s_pfcSnapshot.status = status;
  s_pfcSnapshot.event = event;
  s_pfcSnapshot.appFault = s_pfcAppFault;
  s_pfcSnapshot.softStartState = s_pfcSoftStartState;
  s_pfcSnapshot.pllFrequency = s_pfc.PLL.Frequency;
  s_pfcSnapshot.softStartReference = s_pfcSoftStartReference;
  s_pfcSnapshot.currentReference =
    VOLOOP_PFC_GetCurrentReference(&s_pfc);
  s_pfcSnapshot.currentAmplitudeReference =
    VOLOOP_PFC_GetCurrentAmplitudeReference(&s_pfc);
  s_pfcSnapshot.modulation = VOLOOP_PFC_GetModulation(&s_pfc);
  s_pfcSnapshot.rawGridVoltage =
    Sample_GetRaw(APP_PFC_GRID_VOLTAGE_CHANNEL);
  s_pfcSnapshot.rawGridCurrent =
    Sample_GetRaw(APP_PFC_GRID_CURRENT_CHANNEL);
  s_pfcSnapshot.rawBusVoltage =
    Sample_GetRaw(APP_PFC_BUS_VOLTAGE_CHANNEL);
  s_pfcSnapshot.pwmEnabled =
    ((s_pfcLeftPwmEnabled != 0U) &&
     (s_pfcRightPwmEnabled != 0U)) ? 1U : 0U;
}

static void App_UpdateInvSnapshot(const ThreePhOffInv_InputTypeDef *input,
                                  const ThreePhOffInv_OutputTypeDef *output,
                                  VOLOOP_StatusTypeDef status,
                                  App_EventCode event)
{
  if (input != NULL)
  {
    s_invSnapshot.input = *input;
  }
  if (output != NULL)
  {
    s_invSnapshot.output = *output;
  }

  s_invSnapshot.state = VOLOOP_3phOffInv_GetState(&s_inverter);
  s_invSnapshot.libraryFault =
    VOLOOP_3phOffInv_GetFaultCode(&s_inverter);
  s_invSnapshot.ncoState = VOLOOP_NCO_GetState(&s_inverter.NCO);
  s_invSnapshot.status = status;
  s_invSnapshot.event = event;
  s_invSnapshot.appFault = s_invAppFault;
  s_invSnapshot.softStartState = s_invSoftStartState;
  s_invSnapshot.softStartReferenceRms = s_invSoftStartReferenceRms;
  s_invSnapshot.targetLineVoltageRms = s_targetLineVoltageRms;
  s_invSnapshot.frequency =
    VOLOOP_3phOffInv_GetFrequency(&s_inverter);
  s_invSnapshot.phaseQ31 =
    VOLOOP_3phOffInv_GetPhaseQ31(&s_inverter);
  s_invSnapshot.rawBusVoltage =
    Sample_GetRaw(APP_INV_BUS_VOLTAGE_CHANNEL);
  s_invSnapshot.rawLineVoltageAB =
    Sample_GetRaw(APP_INV_LINE_VOLTAGE_AB_CHANNEL);
  s_invSnapshot.rawLineVoltageBC =
    Sample_GetRaw(APP_INV_LINE_VOLTAGE_BC_CHANNEL);
  s_invSnapshot.rawPhaseCurrentA =
    Sample_GetRaw(APP_INV_PHASE_A_CURRENT_CHANNEL);
  s_invSnapshot.rawPhaseCurrentB =
    Sample_GetRaw(APP_INV_PHASE_B_CURRENT_CHANNEL);
  s_invSnapshot.pwmEnabled = s_invPwmEnabled;
}

static void App_ResetPfcSoftStart(void)
{
  s_pfcSoftStartState = APP_PFC_SOFT_START_IDLE;
  s_pfcSoftStartInitialReference = APP_PFC_TARGET_BUS_VOLTAGE_V;
  s_pfcSoftStartReference = APP_PFC_TARGET_BUS_VOLTAGE_V;
  s_pfcSoftStartStep = 0U;
  s_pfcSoftStartUpdateDivider = 0U;
}

static void App_ResetInvSoftStart(void)
{
  s_invSoftStartState = APP_INV_SOFT_START_IDLE;
  s_invSoftStartReferenceRms = 0.0f;
  s_invSoftStartUpdateDivider = 0U;
}

static void App_StopPfcSoftStart(const PFC_InputTypeDef *input,
                                 VOLOOP_StatusTypeDef status,
                                 App_EventCode event)
{
  PFC_StateTypeDef state;
  VOLOOP_StatusTypeDef stopStatus;

  App_DisablePfcPwm();
  state = VOLOOP_PFC_GetState(&s_pfc);
  if ((state == PFC_WAIT_PLL) || (state == PFC_RUNNING) ||
      (state == PFC_CURRENT_LIMIT))
  {
    stopStatus = VOLOOP_PFC_Stop(&s_pfc);
    if (stopStatus != VOLOOP_OK)
    {
      App_LatchPfcFault(APP_PFC_FAULT_STOP, APP_EVENT_STOP, stopStatus);
      return;
    }
  }

  App_ClearPfcOutputSnapshot();
  App_UpdatePfcSnapshot(input, NULL, status, event);
  App_QueueReport(APP_REPORT_PFC, event, status, 0U, SERIAL_STATUS_OK);
  App_ResetPfcSoftStart();
  s_displayRefreshRequested = 1U;
}

static void App_ClearPfcRuntimeFault(void)
{
  PFC_StateTypeDef state;
  VOLOOP_StatusTypeDef status = VOLOOP_OK;

  App_DisablePfcPwm();
  App_ResetPfcSoftStart();
  state = VOLOOP_PFC_GetState(&s_pfc);
  if ((state == PFC_WAIT_PLL) || (state == PFC_RUNNING) ||
      (state == PFC_CURRENT_LIMIT))
  {
    status = VOLOOP_PFC_Stop(&s_pfc);
    if (status != VOLOOP_OK)
    {
      App_LatchPfcFault(APP_PFC_FAULT_STOP, APP_EVENT_STOP, status);
      return;
    }
  }

  state = VOLOOP_PFC_GetState(&s_pfc);
  if ((state == PFC_ERROR) || (state == PFC_DISABLED))
  {
    status = VOLOOP_PFC_ClearFaultCode(&s_pfc);
    if (status != VOLOOP_OK)
    {
      App_LatchPfcFault(APP_PFC_FAULT_CLEAR, APP_EVENT_CLEAR, status);
      return;
    }
  }

  if (App_IsPfcRuntimeFault(s_pfcAppFault) != 0U)
  {
    s_pfcAppFault = APP_PFC_FAULT_NONE;
  }
  App_ClearPfcOutputSnapshot();
  App_UpdatePfcSnapshot(NULL, NULL, VOLOOP_OK, APP_EVENT_CLEAR);
}

static void App_ClearInvRuntimeFault(void)
{
  ThreePhOffInv_StateTypeDef state;
  VOLOOP_StatusTypeDef status = VOLOOP_OK;

  App_DisableInverterPwm();
  App_ResetInvSoftStart();
  state = VOLOOP_3phOffInv_GetState(&s_inverter);
  if (state == THREEPHOFFINV_RUNNING)
  {
    status = VOLOOP_3phOffInv_Stop(&s_inverter);
    if (status != VOLOOP_OK)
    {
      App_LatchInvFault(APP_INV_FAULT_STOP, APP_EVENT_STOP, status);
      return;
    }
  }

  state = VOLOOP_3phOffInv_GetState(&s_inverter);
  if ((state == THREEPHOFFINV_ERROR) ||
      (state == THREEPHOFFINV_DISABLED))
  {
    status = VOLOOP_3phOffInv_ClearFaultCode(&s_inverter);
    if (status != VOLOOP_OK)
    {
      App_LatchInvFault(APP_INV_FAULT_CLEAR, APP_EVENT_CLEAR, status);
      return;
    }
  }

  if (App_IsInvRuntimeFault(s_invAppFault) != 0U)
  {
    s_invAppFault = APP_INV_FAULT_NONE;
  }
  App_ClearInvOutputSnapshot();
  App_UpdateInvSnapshot(NULL, NULL, VOLOOP_OK, APP_EVENT_CLEAR);
}

static void App_HandleStopClearRequest(void)
{
  if (s_stopClearRequested == 0U)
  {
    return;
  }

  s_stopClearRequested = 0U;
  s_pfcStartRequested = 0U;
  s_invStartRequested = 0U;
  s_frequencyToggleRequested = 0U;
  s_encoderDelta = 0;

  if (s_shutdownState == APP_SHUTDOWN_IDLE)
  {
    ThreePhOffInv_StateTypeDef invState;
    VOLOOP_StatusTypeDef invStatus;

    s_shutdownState = APP_SHUTDOWN_PREPARE;
    App_DisableAllPwm();
    if (s_pfcControlReady != 0U)
    {
      App_StopPfcSoftStart(NULL, VOLOOP_OK, APP_EVENT_STOP);
    }
    else
    {
      App_DisablePfcPwm();
      App_ResetPfcSoftStart();
    }

    if (s_invControlReady != 0U)
    {
      invState = VOLOOP_3phOffInv_GetState(&s_inverter);
      if (invState == THREEPHOFFINV_RUNNING)
      {
        invStatus = VOLOOP_3phOffInv_Stop(&s_inverter);
        if (invStatus != VOLOOP_OK)
        {
          App_LatchInvFault(APP_INV_FAULT_STOP, APP_EVENT_STOP, invStatus);
          s_displayRefreshRequested = 1U;
          return;
        }
        App_ClearInvOutputSnapshot();
        App_UpdateInvSnapshot(NULL, NULL, VOLOOP_OK, APP_EVENT_STOP);
      }
    }
    App_ResetInvSoftStart();
    s_displayRefreshRequested = 1U;
    return;
  }

  s_shutdownState = APP_SHUTDOWN_IDLE;
  App_DisableAllPwm();
  App_ResetPfcSoftStart();
  App_ResetInvSoftStart();

  if (s_pfcControlReady != 0U)
  {
    App_ClearPfcRuntimeFault();
  }
  if (s_invControlReady != 0U)
  {
    App_ClearInvRuntimeFault();
  }
  s_displayRefreshRequested = 1U;
}

static void App_HandlePfcStartRequest(const PFC_InputTypeDef *input)
{
  float initialReference;
  VOLOOP_StatusTypeDef status;

  if (s_shutdownState == APP_SHUTDOWN_PREPARE)
  {
    s_pfcStartRequested = 0U;
    return;
  }

  if (s_pfcStartRequested == 0U)
  {
    return;
  }
  s_pfcStartRequested = 0U;

  if ((s_pfcControlReady == 0U) ||
      (s_pfcAppFault != APP_PFC_FAULT_NONE) ||
      (VOLOOP_PFC_GetFaultCode(&s_pfc) != PFC_FAULT_NONE) ||
      (s_linePresent == 0U))
  {
    s_displayRefreshRequested = 1U;
    return;
  }

  if ((input == NULL) || !isfinite(input->BusVoltage) ||
      (input->BusVoltage < 0.0f))
  {
    App_StopPfcSoftStart(input, VOLOOP_INVALID_PARAM,
                         APP_EVENT_SOFT_START);
    return;
  }

  if (VOLOOP_PFC_GetState(&s_pfc) == PFC_DISABLED)
  {
    initialReference = APP_PFC_TARGET_BUS_VOLTAGE_V;
    if (input->BusVoltage < APP_PFC_TARGET_BUS_VOLTAGE_V)
    {
      initialReference =
        input->BusVoltage + APP_PFC_SOFT_START_HEADROOM_V;
      if (initialReference > APP_PFC_TARGET_BUS_VOLTAGE_V)
      {
        initialReference = APP_PFC_TARGET_BUS_VOLTAGE_V;
      }
    }

    s_pfcSoftStartInitialReference = initialReference;
    s_pfcSoftStartReference = initialReference;
    s_pfcSoftStartStep = 0U;
    s_pfcSoftStartUpdateDivider = 0U;

    status = VOLOOP_PFC_SetValue(&s_pfc, initialReference,
                                 APP_PFC_MAX_GRID_CURRENT_A);
    if (status != VOLOOP_OK)
    {
      App_StopPfcSoftStart(input, status, APP_EVENT_SET_VALUE);
      return;
    }

    status = VOLOOP_PFC_Start(&s_pfc);
    if (status != VOLOOP_OK)
    {
      App_LatchPfcFault(APP_PFC_FAULT_START, APP_EVENT_START, status);
      return;
    }

    s_pfcSoftStartState =
      (initialReference >= APP_PFC_TARGET_BUS_VOLTAGE_V)
        ? APP_PFC_SOFT_START_COMPLETE
        : APP_PFC_SOFT_START_RAMPING;
    App_UpdatePfcSnapshot(input, NULL, status, APP_EVENT_START);
  }
  s_displayRefreshRequested = 1U;
}

static void App_UpdatePfcSoftStart(const PFC_InputTypeDef *input)
{
  PFC_StateTypeDef state;
  VOLOOP_StatusTypeDef status;

  if (s_pfcSoftStartState != APP_PFC_SOFT_START_RAMPING)
  {
    return;
  }
  if (s_linePresent == 0U)
  {
    App_ResetPfcSoftStart();
    return;
  }

  state = VOLOOP_PFC_GetState(&s_pfc);
  if ((state != PFC_WAIT_PLL) && (state != PFC_RUNNING) &&
      (state != PFC_CURRENT_LIMIT))
  {
    App_ResetPfcSoftStart();
    return;
  }

  s_pfcSoftStartUpdateDivider++;
  if (s_pfcSoftStartUpdateDivider < APP_PFC_SOFT_START_UPDATE_DIVIDER)
  {
    return;
  }
  s_pfcSoftStartUpdateDivider = 0U;

  s_pfcSoftStartStep++;
  s_pfcSoftStartReference =
    s_pfcSoftStartInitialReference +
    ((float)s_pfcSoftStartStep * APP_PFC_SOFT_START_STEP_V);
  if (s_pfcSoftStartReference >= APP_PFC_TARGET_BUS_VOLTAGE_V)
  {
    s_pfcSoftStartReference = APP_PFC_TARGET_BUS_VOLTAGE_V;
  }

  status = VOLOOP_PFC_SetValue(&s_pfc, s_pfcSoftStartReference,
                               APP_PFC_MAX_GRID_CURRENT_A);
  if (status != VOLOOP_OK)
  {
    App_StopPfcSoftStart(input, status, APP_EVENT_SET_VALUE);
    return;
  }

  if (s_pfcSoftStartReference >= APP_PFC_TARGET_BUS_VOLTAGE_V)
  {
    s_pfcSoftStartState = APP_PFC_SOFT_START_COMPLETE;
    s_displayRefreshRequested = 1U;
  }
}

static void App_HandleInvRequests(void)
{
  VOLOOP_StatusTypeDef status;
  ThreePhOffInv_StateTypeDef state;
  int16_t encoderDelta;

  if (s_shutdownState == APP_SHUTDOWN_PREPARE)
  {
    s_encoderDelta = 0;
    s_frequencyToggleRequested = 0U;
    s_invStartRequested = 0U;
    return;
  }

  encoderDelta = s_encoderDelta;
  s_encoderDelta = 0;
  if (encoderDelta != 0)
  {
    float requestedVoltage;

    if ((s_invControlReady != 0U) &&
        (s_invAppFault == APP_INV_FAULT_NONE))
    {
      state = VOLOOP_3phOffInv_GetState(&s_inverter);
      if ((state == THREEPHOFFINV_DISABLED) ||
          (state == THREEPHOFFINV_RUNNING))
      {
        requestedVoltage =
          s_targetLineVoltageRms +
          ((float)encoderDelta * APP_INV_TARGET_LINE_VOLTAGE_RMS_STEP_V);
        if (requestedVoltage < APP_INV_TARGET_LINE_VOLTAGE_RMS_MIN_V)
        {
          requestedVoltage = APP_INV_TARGET_LINE_VOLTAGE_RMS_MIN_V;
        }
        else if (requestedVoltage > APP_INV_TARGET_LINE_VOLTAGE_RMS_MAX_V)
        {
          requestedVoltage = APP_INV_TARGET_LINE_VOLTAGE_RMS_MAX_V;
        }

        if (requestedVoltage != s_targetLineVoltageRms)
        {
          status = VOLOOP_OK;
          if ((state != THREEPHOFFINV_RUNNING) ||
              (s_invSoftStartState != APP_INV_SOFT_START_RAMPING))
          {
            status = VOLOOP_3phOffInv_SetLineVoltagePeak(
              &s_inverter, App_LineVoltageRmsToPeak(requestedVoltage));
          }
          if (status != VOLOOP_OK)
          {
            App_LatchInvFault(APP_INV_FAULT_SET_VALUE,
                              APP_EVENT_SET_VALUE, status);
          }
          else
          {
            s_targetLineVoltageRms = requestedVoltage;
            App_UpdateInvSnapshot(NULL, NULL, status,
                                  APP_EVENT_SET_VALUE);
            s_displayRefreshRequested = 1U;
          }
        }
      }
    }
  }

  if (s_frequencyToggleRequested != 0U)
  {
    float requestedFrequency;

    s_frequencyToggleRequested = 0U;
    if ((s_invControlReady != 0U) &&
        (s_invAppFault == APP_INV_FAULT_NONE))
    {
      state = VOLOOP_3phOffInv_GetState(&s_inverter);
      if ((state == THREEPHOFFINV_DISABLED) ||
          (state == THREEPHOFFINV_RUNNING))
      {
        requestedFrequency =
          (s_targetOutputFrequency == APP_INV_DEFAULT_FREQUENCY_HZ) ?
          APP_INV_ALTERNATE_FREQUENCY_HZ :
          APP_INV_DEFAULT_FREQUENCY_HZ;
        status = VOLOOP_3phOffInv_SetFrequency(
          &s_inverter, requestedFrequency);
        if (status != VOLOOP_OK)
        {
          App_LatchInvFault(APP_INV_FAULT_SET_FREQUENCY,
                            APP_EVENT_SET_FREQUENCY, status);
        }
        else
        {
          s_targetOutputFrequency = requestedFrequency;
          App_UpdateInvSnapshot(NULL, NULL, status,
                                APP_EVENT_SET_FREQUENCY);
          s_displayRefreshRequested = 1U;
        }
      }
    }
  }

  if (s_invStartRequested == 0U)
  {
    return;
  }
  s_invStartRequested = 0U;

  if ((s_invControlReady == 0U) ||
      (s_invAppFault != APP_INV_FAULT_NONE) ||
      ((APP_INV_PFC_INTERLOCK_ENABLED != 0U) &&
       (s_pfcSoftStartState != APP_PFC_SOFT_START_COMPLETE)) ||
      (VOLOOP_3phOffInv_GetFaultCode(&s_inverter) !=
       THREEPHOFFINV_FAULT_NONE))
  {
    s_displayRefreshRequested = 1U;
    return;
  }

  state = VOLOOP_3phOffInv_GetState(&s_inverter);
  if (state == THREEPHOFFINV_DISABLED)
  {
    App_ResetInvSoftStart();
    status = VOLOOP_3phOffInv_SetLineVoltagePeak(
      &s_inverter, 0.0f);
    if (status != VOLOOP_OK)
    {
      App_LatchInvFault(APP_INV_FAULT_SET_VALUE,
                        APP_EVENT_SET_VALUE, status);
      return;
    }

    status = VOLOOP_3phOffInv_Start(&s_inverter);
    if (status != VOLOOP_OK)
    {
      App_LatchInvFault(APP_INV_FAULT_START, APP_EVENT_START, status);
      return;
    }
    s_invSoftStartState =
      (s_targetLineVoltageRms <= 0.0f)
        ? APP_INV_SOFT_START_COMPLETE
        : APP_INV_SOFT_START_RAMPING;
    App_UpdateInvSnapshot(NULL, NULL, status, APP_EVENT_START);
  }
  s_displayRefreshRequested = 1U;
}

static void App_UpdateInvSoftStart(void)
{
  float nextReference;
  VOLOOP_StatusTypeDef status;

  if (s_shutdownState == APP_SHUTDOWN_PREPARE)
  {
    return;
  }

  if (s_invSoftStartState != APP_INV_SOFT_START_RAMPING)
  {
    return;
  }
  if (VOLOOP_3phOffInv_GetState(&s_inverter) !=
      THREEPHOFFINV_RUNNING)
  {
    App_ResetInvSoftStart();
    return;
  }

  s_invSoftStartUpdateDivider++;
  if (s_invSoftStartUpdateDivider < APP_INV_SOFT_START_UPDATE_DIVIDER)
  {
    return;
  }
  s_invSoftStartUpdateDivider = 0U;

  nextReference = s_invSoftStartReferenceRms;
  if (nextReference < s_targetLineVoltageRms)
  {
    nextReference += APP_INV_SOFT_START_STEP_RMS_V;
    if (nextReference >= s_targetLineVoltageRms)
    {
      nextReference = s_targetLineVoltageRms;
    }
  }
  else if (nextReference > s_targetLineVoltageRms)
  {
    nextReference -= APP_INV_SOFT_START_STEP_RMS_V;
    if (nextReference <= s_targetLineVoltageRms)
    {
      nextReference = s_targetLineVoltageRms;
    }
  }

  status = VOLOOP_3phOffInv_SetLineVoltagePeak(
    &s_inverter, App_LineVoltageRmsToPeak(nextReference));
  if (status != VOLOOP_OK)
  {
    App_LatchInvFault(APP_INV_FAULT_SET_VALUE,
                      APP_EVENT_SOFT_START, status);
    return;
  }
  s_invSoftStartReferenceRms = nextReference;

  if (s_invSoftStartReferenceRms == s_targetLineVoltageRms)
  {
    s_invSoftStartState = APP_INV_SOFT_START_COMPLETE;
    s_displayRefreshRequested = 1U;
  }
}

static void App_RunPfcControl(const PFC_InputTypeDef *input)
{
  PFC_OutputTypeDef output = { 0 };
  PFC_StateTypeDef state;
  VOLOOP_StatusTypeDef status;

  if (s_pfcControlReady == 0U)
  {
    App_DisablePfcPwm();
    App_UpdatePfcSnapshot(input, NULL, VOLOOP_INVALID_STATE,
                          APP_EVENT_NONE);
    return;
  }

  if (s_pfcAppFault != APP_PFC_FAULT_NONE)
  {
    App_DisablePfcPwm();
    App_UpdatePfcSnapshot(input, NULL, VOLOOP_INVALID_STATE,
                          s_pfcSnapshot.event);
    App_UpdateModulationDac();
    return;
  }

  state = VOLOOP_PFC_GetState(&s_pfc);
  if (state == PFC_ERROR)
  {
    App_LatchPfcFault(APP_PFC_FAULT_SYNC, APP_EVENT_STATE,
                      VOLOOP_INVALID_STATE);
    App_UpdatePfcSnapshot(input, NULL, VOLOOP_INVALID_STATE,
                          APP_EVENT_STATE);
    App_UpdateModulationDac();
    return;
  }

  if (s_linePresent == 0U)
  {
    App_ResetPfcSoftStart();
    if ((state == PFC_WAIT_PLL) || (state == PFC_RUNNING) ||
        (state == PFC_CURRENT_LIMIT))
    {
      status = VOLOOP_PFC_Stop(&s_pfc);
      if (status != VOLOOP_OK)
      {
        App_LatchPfcFault(APP_PFC_FAULT_STOP, APP_EVENT_STOP, status);
        return;
      }
    }
    App_DisablePfcPwm();
    App_ClearPfcOutputSnapshot();
    App_UpdatePfcSnapshot(input, NULL, VOLOOP_OK, APP_EVENT_NONE);
    App_UpdateModulationDac();
    return;
  }

  status = VOLOOP_PFC_Sync(&s_pfc, input, &output);
  App_UpdatePfcSnapshot(input, &output, status, APP_EVENT_SYNC);
  App_UpdateModulationDac();
  if (status != VOLOOP_OK)
  {
    App_LatchPfcFault(APP_PFC_FAULT_SYNC, APP_EVENT_SYNC, status);
    return;
  }

  if (App_ApplyPfcOutput(&output) == 0U)
  {
    App_LatchPfcFault(APP_PFC_FAULT_INVALID_OUTPUT,
                      APP_EVENT_OUTPUT, VOLOOP_INVALID_PARAM);
    return;
  }
  App_UpdatePfcSnapshot(input, &output, status, APP_EVENT_NONE);
}

static void App_RunInvControl(const ThreePhOffInv_InputTypeDef *input)
{
  ThreePhOffInv_OutputTypeDef output = { 0 };
  ThreePhOffInv_StateTypeDef state;
  VOLOOP_StatusTypeDef status;

  if (s_invControlReady == 0U)
  {
    App_DisableInverterPwm();
    App_UpdateInvSnapshot(input, NULL, VOLOOP_INVALID_STATE,
                          APP_EVENT_NONE);
    return;
  }

  if (s_invAppFault != APP_INV_FAULT_NONE)
  {
    App_DisableInverterPwm();
    App_UpdateInvSnapshot(input, NULL, VOLOOP_INVALID_STATE,
                          s_invSnapshot.event);
    return;
  }

  state = VOLOOP_3phOffInv_GetState(&s_inverter);
  if (state == THREEPHOFFINV_ERROR)
  {
    App_LatchInvFault(APP_INV_FAULT_STATE, APP_EVENT_STATE,
                      VOLOOP_INVALID_STATE);
    App_UpdateInvSnapshot(input, NULL, VOLOOP_INVALID_STATE,
                          APP_EVENT_STATE);
    return;
  }

  if ((APP_INV_PFC_INTERLOCK_ENABLED != 0U) &&
      (state == THREEPHOFFINV_RUNNING) &&
      (s_pfcSoftStartState != APP_PFC_SOFT_START_COMPLETE) &&
      (s_shutdownState != APP_SHUTDOWN_PREPARE))
  {
    status = VOLOOP_3phOffInv_Stop(&s_inverter);
    if (status != VOLOOP_OK)
    {
      App_LatchInvFault(APP_INV_FAULT_STOP, APP_EVENT_STOP, status);
      return;
    }
    App_ResetInvSoftStart();
    state = VOLOOP_3phOffInv_GetState(&s_inverter);
  }

  if (state != THREEPHOFFINV_RUNNING)
  {
    App_DisableInverterPwm();
    App_ClearInvOutputSnapshot();
    App_UpdateInvSnapshot(input, NULL, VOLOOP_OK, APP_EVENT_NONE);
    return;
  }

  status = VOLOOP_3phOffInv_Sync(&s_inverter, input, &output);
  App_UpdateInvSnapshot(input, &output, status, APP_EVENT_SYNC);
  if (status != VOLOOP_OK)
  {
    App_LatchInvFault(APP_INV_FAULT_SYNC, APP_EVENT_SYNC, status);
    return;
  }

  if (VOLOOP_3phOffInv_GetState(&s_inverter) ==
      THREEPHOFFINV_ERROR)
  {
    App_LatchInvFault(APP_INV_FAULT_STATE, APP_EVENT_STATE,
                      VOLOOP_INVALID_STATE);
    return;
  }

  if (App_ApplyInvOutput(&output) == 0U)
  {
    App_LatchInvFault(APP_INV_FAULT_INVALID_OUTPUT,
                      APP_EVENT_OUTPUT, VOLOOP_INVALID_PARAM);
    return;
  }
  App_UpdateInvSnapshot(input, &output, status, APP_EVENT_NONE);
}

static const char *App_PfcStateText(PFC_StateTypeDef state,
                                    App_PfcSoftStartState softStartState)
{
  if (softStartState == APP_PFC_SOFT_START_RAMPING)
  {
    return "SOFT";
  }

  switch (state)
  {
    case PFC_DISABLED:
      return "DIS";
    case PFC_WAIT_PLL:
      return "WAIT";
    case PFC_RUNNING:
      return "RUN";
    case PFC_CURRENT_LIMIT:
      return "LIM";
    case PFC_ERROR:
      return "ERR";
    case PFC_RESET:
    default:
      return "RST";
  }
}

static const char *App_InvStateText(ThreePhOffInv_StateTypeDef state,
                                    App_InvSoftStartState softStartState)
{
  if (softStartState == APP_INV_SOFT_START_RAMPING)
  {
    return "SOFT";
  }

  switch (state)
  {
    case THREEPHOFFINV_DISABLED:
      return "OFF";
    case THREEPHOFFINV_RUNNING:
      return "RUN";
    case THREEPHOFFINV_ERROR:
      return "FLT";
    case THREEPHOFFINV_RESET:
    default:
      return "RST";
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

static uint8_t App_HasFault(const App_PfcSnapshot *pfc,
                            const App_InvSnapshot *inverter,
                            App_SystemFaultCode systemFault)
{
  return ((systemFault != APP_SYSTEM_FAULT_NONE) ||
          (pfc->appFault != APP_PFC_FAULT_NONE) ||
          (pfc->libraryFault != PFC_FAULT_NONE) ||
          (inverter->appFault != APP_INV_FAULT_NONE) ||
          (inverter->libraryFault != THREEPHOFFINV_FAULT_NONE)) ? 1U : 0U;
}

static void App_DrawDisplay(void)
{
  App_PfcSnapshot pfc;
  App_InvSnapshot inverter;
  App_SystemFaultCode systemFault;
  App_ShutdownState shutdownState;
  App_DisplayPage displayPage;
  char line[APP_DISPLAY_LINE_SIZE];
  char busVoltage[16];
  char outputVoltage[16];
  char sampleValue1[16];
  char sampleValue2[16];
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  pfc = s_pfcSnapshot;
  inverter = s_invSnapshot;
  systemFault = s_systemFault;
  shutdownState = s_shutdownState;
  displayPage = s_displayPage;
  if (primask == 0U)
  {
    __enable_irq();
  }

  (void)OLEDGFX_Clear();
  if (App_HasFault(&pfc, &inverter, systemFault) == 0U)
  {
    if (displayPage == APP_DISPLAY_PAGE_SAMPLES)
    {
      App_FormatTenths(sampleValue1, sizeof(sampleValue1),
                       pfc.input.GridVoltage);
      App_FormatTenths(sampleValue2, sizeof(sampleValue2),
                       pfc.input.GridCurrent);
      (void)snprintf(line, sizeof(line), "G:%s I:%s",
                     sampleValue1, sampleValue2);
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1,
                         line, OLEDGFX_Clip);

      App_FormatTenths(sampleValue1, sizeof(sampleValue1),
                       pfc.input.BusVoltage);
      App_FormatTenths(sampleValue2, sizeof(sampleValue2),
                       inverter.input.LineVoltageAB);
      (void)snprintf(line, sizeof(line), "B:%s AB:%s",
                     sampleValue1, sampleValue2);
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2,
                         line, OLEDGFX_Clip);

      App_FormatTenths(sampleValue1, sizeof(sampleValue1),
                       inverter.input.LineVoltageBC);
      (void)snprintf(line, sizeof(line), "BC:%s", sampleValue1);
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3,
                         line, OLEDGFX_Clip);

      App_FormatTenths(sampleValue1, sizeof(sampleValue1),
                       inverter.input.PhaseCurrentA);
      App_FormatTenths(
        sampleValue2, sizeof(sampleValue2),
        -(inverter.input.PhaseCurrentA + inverter.input.PhaseCurrentC));
      (void)snprintf(line, sizeof(line), "IA:%s IB:%s",
                     sampleValue1, sampleValue2);
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4,
                         line, OLEDGFX_Clip);
    }
    else
    {
      if (shutdownState == APP_SHUTDOWN_PREPARE)
      {
        (void)snprintf(line, sizeof(line), "PFC:%s PREP",
                       App_PfcStateText(pfc.state,
                                        pfc.softStartState));
      }
      else
      {
        (void)snprintf(line, sizeof(line), "PFC:%s PLL:%c",
                       App_PfcStateText(pfc.state,
                                        pfc.softStartState),
                       App_PllText(pfc.pllLock));
      }
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1,
                         line, OLEDGFX_Clip);

      (void)snprintf(line, sizeof(line), "INV:%s F:%uHz",
                     App_InvStateText(inverter.state,
                                      inverter.softStartState),
                     (unsigned int)(inverter.frequency + 0.5f));
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2,
                         line, OLEDGFX_Clip);

      if (shutdownState == APP_SHUTDOWN_PREPARE)
      {
        (void)snprintf(line, sizeof(line), "B3:ALL OFF");
      }
      else
      {
        App_FormatTenths(outputVoltage, sizeof(outputVoltage),
                         inverter.targetLineVoltageRms);
        (void)snprintf(line, sizeof(line), "SET:%sVrms",
                       outputVoltage);
      }
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3,
                         line, OLEDGFX_Clip);

      App_FormatTenths(busVoltage, sizeof(busVoltage),
                       pfc.input.BusVoltage);
      (void)snprintf(line, sizeof(line), "BUS:%sV ERR:0",
                     busVoltage);
      OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4,
                         line, OLEDGFX_Clip);
    }
  }
  else
  {
    if (shutdownState == APP_SHUTDOWN_PREPARE)
    {
      (void)snprintf(line, sizeof(line), "PREP S:%02u",
                     (unsigned int)systemFault);
    }
    else
    {
      (void)snprintf(line, sizeof(line), "ERR S:%02u",
                     (unsigned int)systemFault);
    }
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1,
                       line, OLEDGFX_Clip);

    (void)snprintf(line, sizeof(line), "P:%s %c A:%02u/%u",
                   App_PfcStateText(pfc.state, pfc.softStartState),
                   App_PllText(pfc.pllLock),
                   (unsigned int)pfc.appFault,
                   (unsigned int)pfc.libraryFault);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_2,
                       line, OLEDGFX_Clip);

    (void)snprintf(line, sizeof(line), "I:%s A:%02u/%u",
                   App_InvStateText(inverter.state,
                                    inverter.softStartState),
                   (unsigned int)inverter.appFault,
                   (unsigned int)inverter.libraryFault);
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_3,
                       line, OLEDGFX_Clip);

    if (shutdownState == APP_SHUTDOWN_PREPARE)
    {
      (void)snprintf(line, sizeof(line), "B3:OFF+CLR");
    }
    else
    {
      (void)snprintf(line, sizeof(line), "PWM P:%s I:%s",
                     (pfc.pwmEnabled != 0U) ? "ON" : "OFF",
                     (inverter.pwmEnabled != 0U) ? "ON" : "OFF");
    }
    OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_4,
                       line, OLEDGFX_Clip);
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

static void App_ServiceSerialHealth(void)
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
    App_QueueReport(APP_REPORT_SERIAL_TX, APP_EVENT_SERIAL,
                    VOLOOP_ERROR, errors, recoveryStatus);
  }
  if ((events & SERIAL_EVENT_RX_ERROR) != 0U)
  {
    serial_rx_error_mask_t errors = serial_stream_take_rx_errors();

    recoveryStatus = SERIAL_STATUS_OK;
    if (serial_stream_get_rx_state() == SERIAL_RX_STATE_FAULT)
    {
      recoveryStatus = serial_stream_recover_rx();
    }
    App_QueueReport(APP_REPORT_SERIAL_RX, APP_EVENT_SERIAL,
                    VOLOOP_ERROR, errors, recoveryStatus);
  }
}

static void App_ServiceSerialReport(void)
{
  App_ReportSnapshot report;
  int length;
  uint32_t primask;

  App_ServiceSerialHealth();
  if ((s_serialAvailable == 0U) || (s_reportPending == 0U))
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  report = s_reportSnapshot;
  if (primask == 0U)
  {
    __enable_irq();
  }

  if ((report.code == APP_REPORT_SERIAL_TX) ||
      (report.code == APP_REPORT_SERIAL_RX))
  {
    length = snprintf(
      s_serialReport, sizeof(s_serialReport),
      "SERIAL %s ERROR flags=0x%08lX recovery=%u\r\n",
      (report.code == APP_REPORT_SERIAL_TX) ? "TX" : "RX",
      (unsigned long)report.serialErrors,
      (unsigned int)report.serialRecoveryStatus);
  }
  else
  {
    length = snprintf(
      s_serialReport, sizeof(s_serialReport),
      "APP ERROR src=%u event=%u status=%u sys=%u "
      "p_app=%u p_state=%u p_fault=%u p_ss=%u p_ssref_dV=%ld "
      "pll_lock=%u pll_state=%u "
      "pll_nco=%u pll_mHz=%ld raw_vin=%u raw_iin=%u raw_bus=%u "
      "vin_dV=%ld iin_dA=%ld bus_dV=%ld iref_mA=%ld "
      "iref_peak_mA=%ld p_pwm=%u p_left_ppm=%ld p_right_ppm=%ld "
      "i_app=%u i_state=%u i_fault=%u i_ss=%u i_ssref_rms_dV=%ld "
      "i_nco=%u freq_mHz=%ld "
      "phase_q31=%ld raw_vbus=%u raw_vab=%u raw_vbc=%u "
      "raw_ia=%u raw_ib=%u vbus_dV=%ld vab_dV=%ld vbc_dV=%ld "
      "ia_dA=%ld ib_dA=%ld ic_dA=%ld "
      "i_pwm=%u duty_a_ppm=%ld duty_b_ppm=%ld duty_c_ppm=%ld\r\n",
      (unsigned int)report.code,
      (unsigned int)report.event,
      (unsigned int)report.status,
      (unsigned int)report.systemFault,
      (unsigned int)report.pfc.appFault,
      (unsigned int)report.pfc.state,
      (unsigned int)report.pfc.libraryFault,
      (unsigned int)report.pfc.softStartState,
      (long)App_ScaleFloat(
        report.pfc.softStartReference, APP_VALUE_TENTHS_SCALE),
      (unsigned int)report.pfc.pllLock,
      (unsigned int)report.pfc.pllState,
      (unsigned int)report.pfc.ncoState,
      (long)App_ScaleFloat(
        report.pfc.pllFrequency, APP_FREQUENCY_MILLIHZ_SCALE),
      (unsigned int)report.pfc.rawGridVoltage,
      (unsigned int)report.pfc.rawGridCurrent,
      (unsigned int)report.pfc.rawBusVoltage,
      (long)App_ScaleFloat(
        report.pfc.input.GridVoltage, APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        report.pfc.input.GridCurrent, APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        report.pfc.input.BusVoltage, APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        report.pfc.currentReference, 1000.0f),
      (long)App_ScaleFloat(
        report.pfc.currentAmplitudeReference, 1000.0f),
      (unsigned int)report.pfc.pwmEnabled,
      (long)App_ScaleFloat(
        report.pfc.output.LeftLegDuty, APP_DUTY_PPM_SCALE),
      (long)App_ScaleFloat(
        report.pfc.output.RightLegDuty, APP_DUTY_PPM_SCALE),
      (unsigned int)report.inverter.appFault,
      (unsigned int)report.inverter.state,
      (unsigned int)report.inverter.libraryFault,
      (unsigned int)report.inverter.softStartState,
      (long)App_ScaleFloat(
        report.inverter.softStartReferenceRms, APP_VALUE_TENTHS_SCALE),
      (unsigned int)report.inverter.ncoState,
      (long)App_ScaleFloat(
        report.inverter.frequency, APP_FREQUENCY_MILLIHZ_SCALE),
      (long)report.inverter.phaseQ31,
      (unsigned int)report.inverter.rawBusVoltage,
      (unsigned int)report.inverter.rawLineVoltageAB,
      (unsigned int)report.inverter.rawLineVoltageBC,
      (unsigned int)report.inverter.rawPhaseCurrentA,
      (unsigned int)report.inverter.rawPhaseCurrentB,
      (long)App_ScaleFloat(
        report.inverter.input.BusVoltage,
        APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        report.inverter.input.LineVoltageAB,
        APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        report.inverter.input.LineVoltageBC,
        APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        report.inverter.input.PhaseCurrentA,
        APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        -(report.inverter.input.PhaseCurrentA +
          report.inverter.input.PhaseCurrentC),
        APP_VALUE_TENTHS_SCALE),
      (long)App_ScaleFloat(
        report.inverter.input.PhaseCurrentC,
        APP_VALUE_TENTHS_SCALE),
      (unsigned int)report.inverter.pwmEnabled,
      (long)App_ScaleFloat(
        report.inverter.output.PhaseADuty, APP_DUTY_PPM_SCALE),
      (long)App_ScaleFloat(
        report.inverter.output.PhaseBDuty, APP_DUTY_PPM_SCALE),
      (long)App_ScaleFloat(
        report.inverter.output.PhaseCDuty, APP_DUTY_PPM_SCALE));
  }

  if ((length > 0) && ((size_t)length < sizeof(s_serialReport)) &&
      (serial_stream_try_write(s_serialReport, (size_t)length) ==
       SERIAL_STATUS_OK))
  {
    primask = __get_PRIMASK();
    __disable_irq();
    if (s_reportSnapshot.code == report.code)
    {
      s_reportPending = 0U;
      s_reportSnapshot.code = APP_REPORT_NONE;
    }
    if (primask == 0U)
    {
      __enable_irq();
    }
  }
}

static void App_ServiceEncoder(void)
{
  int16_t delta = Encoder_PopCount();
  int32_t accumulated;
  uint32_t primask;

  if (delta == 0)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  accumulated = (int32_t)s_encoderDelta + (int32_t)delta;
  if (accumulated > 32767)
  {
    accumulated = 32767;
  }
  else if (accumulated < -32768)
  {
    accumulated = -32768;
  }
  s_encoderDelta = (int16_t)accumulated;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

void Scheduler_Button1Callback(void)
{
  s_pfcStartRequested = 1U;
}

void Scheduler_Button2Callback(void)
{
  s_invStartRequested = 1U;
}

void Scheduler_Button3Callback(void)
{
  s_stopClearRequested = 1U;
  App_DisableAllPwm();
}

void Scheduler_Button4Callback(void)
{
  s_displayPage =
    (s_displayPage == APP_DISPLAY_PAGE_STATUS)
      ? APP_DISPLAY_PAGE_SAMPLES
      : APP_DISPLAY_PAGE_STATUS;
  s_displayRefreshRequested = 1U;
}

void Scheduler_EncoderButtonCallback(void)
{
  s_frequencyToggleRequested = 1U;
}

void App_HRTIM_RepetitionEventCallback(void)
{
  LED_SetLED1State(0U);

  PFC_InputTypeDef pfcInput = { 0 };
  ThreePhOffInv_InputTypeDef invInput = { 0 };

  if (s_sharedControlReady == 0U)
  {
    App_DisableAllPwm();
    LED_SetLED1State(1U);
    return;
  }

  App_ReadPfcInput(&pfcInput);
  App_ReadInvInput(&invInput);
  (void)App_UpdateLinePresence(pfcInput.GridVoltage);

  App_HandleStopClearRequest();
  if (s_shutdownState == APP_SHUTDOWN_PREPARE)
  {
    App_DisableAllPwm();
    LED_SetLED1State(1U);
    return;
  }

  if (App_HasActivePowerFault() != 0U)
  {
    App_DisableAllPwm();
    LED_SetLED1State(1U);
    return;
  }

  App_HandlePfcStartRequest(&pfcInput);
  App_UpdatePfcSoftStart(&pfcInput);
  App_HandleInvRequests();
  App_UpdateInvSoftStart();
  if (App_HasActivePowerFault() != 0U)
  {
    App_DisableAllPwm();
    LED_SetLED1State(1U);
    return;
  }

  App_RunPfcControl(&pfcInput);
  if (App_HasActivePowerFault() != 0U)
  {
    App_DisableAllPwm();
    LED_SetLED1State(1U);
    return;
  }

  App_RunInvControl(&invInput);
  if (App_HasActivePowerFault() != 0U)
  {
    App_DisableAllPwm();
  }
  LED_SetLED1State(1U);
}

void app_Run(void)
{
  PID_InitTypeDef pfcPllPid = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_PFC_PLL_GAIN,
      .zero = APP_PFC_PLL_ZERO_HZ,
      .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef pfcBusVoltagePid = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_PFC_BUS_VOLTAGE_GAIN,
      .zero = APP_PFC_BUS_VOLTAGE_ZERO_HZ,
      .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef pfcGridCurrentPid = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_PFC_GRID_CURRENT_GAIN,
      .zero = APP_PFC_GRID_CURRENT_ZERO_HZ,
      .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  NCO_InitTypeDef pfcNco = {
    .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    .initialFrequency = APP_PFC_LINE_FREQUENCY_HZ,
    .initialRad = 0.0f,
  };
  PLL_InitTypeDef pfcPll = {
    .LoopFilterInit = &pfcPllPid,
    .NCOInit = &pfcNco,
    .triggerFrequency = APP_CONTROL_FREQUENCY_HZ,
  };
  PFC_ConfigTypeDef pfcConfig = {
    .BusOverVoltageThreshold = APP_PFC_BUS_OVERVOLTAGE_V,
    .GridOverCurrentThreshold = APP_PFC_GRID_OVERCURRENT_A,
    .MinHighFrequencyDuty = APP_PFC_MIN_HIGH_FREQUENCY_DUTY,
    .MaxHighFrequencyDuty = APP_PFC_MAX_HIGH_FREQUENCY_DUTY,
    .ZeroCrossingDeadband = APP_PFC_ZERO_CROSSING_DEADBAND,
  };
  PFC_InitTypeDef pfcInit = {
    .PLLInit = &pfcPll,
    .BusVoltagePIDInit = &pfcBusVoltagePid,
    .GridCurrentPIDInit = &pfcGridCurrentPid,
    .Config = &pfcConfig,
    .TriggerFrequency = APP_CONTROL_FREQUENCY_HZ,
  };
  PID_InitTypeDef invVoltageDPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_INV_VOLTAGE_PI_GAIN,
      .zero = APP_INV_VOLTAGE_PI_ZERO_HZ,
      .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef invVoltageQPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_INV_VOLTAGE_PI_GAIN,
      .zero = APP_INV_VOLTAGE_PI_ZERO_HZ,
      .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef invCurrentDPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_INV_CURRENT_PI_GAIN,
      .zero = APP_INV_CURRENT_PI_ZERO_HZ,
      .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  PID_InitTypeDef invCurrentQPi = {
    .mode = PID_OneZero,
    .init.OneZero = {
      .gain = APP_INV_CURRENT_PI_GAIN,
      .zero = APP_INV_CURRENT_PI_ZERO_HZ,
      .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    },
  };
  NCO_InitTypeDef invNco = {
    .triggerFrequency = APP_CONTROL_FREQUENCY_HZ_U32,
    .initialFrequency = APP_INV_DEFAULT_FREQUENCY_HZ,
    .initialRad = APP_INV_INITIAL_PHASE_RAD,
  };
  ThreePhOffInv_ConfigTypeDef invConfig = {
    .LineOverVoltageThreshold = APP_INV_LINE_OVERVOLTAGE_V,
    .PhaseOverCurrentThreshold = APP_INV_PHASE_OVERCURRENT_A,
    .BusUnderVoltageThreshold = APP_INV_BUS_UNDERVOLTAGE_V,
    .BusOverVoltageThreshold = APP_INV_BUS_OVERVOLTAGE_V,
  };
  ThreePhOffInv_InitTypeDef invInit = {
    .NCOInit = &invNco,
    .Config = &invConfig,
    .VoltageDControllerInit = &invVoltageDPi,
    .VoltageQControllerInit = &invVoltageQPi,
    .CurrentDControllerInit = &invCurrentDPi,
    .CurrentQControllerInit = &invCurrentQPi,
  };
  VOLOOP_StatusTypeDef status;

  LED_SetLED1State(1U);
  App_DisableAllPwm();

  if (serial_stream_init(&huart1) == SERIAL_STATUS_OK)
  {
    if (serial_stream_start() == SERIAL_STATUS_OK)
    {
      s_serialAvailable = 1U;
    }
    else
    {
      App_LatchSystemFault(APP_SYSTEM_FAULT_SERIAL_START);
    }
  }
  else
  {
    App_LatchSystemFault(APP_SYSTEM_FAULT_SERIAL_INIT);
  }

  if (OLEDGFX_Init() == OLEDGFX_OK)
  {
    s_oledAvailable = 1U;
  }
  else
  {
    App_LatchSystemFault(APP_SYSTEM_FAULT_OLED_INIT);
  }

  if (Sample_Init() != SAMPLE_OK)
  {
    App_LatchSystemFault(APP_SYSTEM_FAULT_SAMPLE_INIT);
  }

  if (PWM_Init(APP_INV_PHASE_A_PWM_TIMER) != HAL_OK)
  {
    App_LatchInvFault(APP_INV_FAULT_PWM_A_INIT,
                      APP_EVENT_INIT, VOLOOP_ERROR);
  }
  if (PWM_Init(APP_INV_PHASE_B_PWM_TIMER) != HAL_OK)
  {
    App_LatchInvFault(APP_INV_FAULT_PWM_B_INIT,
                      APP_EVENT_INIT, VOLOOP_ERROR);
  }
  if (PWM_Init(APP_INV_PHASE_C_PWM_TIMER) != HAL_OK)
  {
    App_LatchInvFault(APP_INV_FAULT_PWM_C_INIT,
                      APP_EVENT_INIT, VOLOOP_ERROR);
  }
  if (PWM_Init(APP_PFC_LEFT_PWM_TIMER) != HAL_OK)
  {
    App_LatchPfcFault(APP_PFC_FAULT_PWM_E_INIT,
                      APP_EVENT_INIT, VOLOOP_ERROR);
  }
  if (PWM_Init(APP_PFC_RIGHT_PWM_TIMER) != HAL_OK)
  {
    App_LatchPfcFault(APP_PFC_FAULT_PWM_F_INIT,
                      APP_EVENT_INIT, VOLOOP_ERROR);
  }
  App_DisableAllPwm();

  status = VOLOOP_PFC_Init(&s_pfc, &pfcInit);
  if (status != VOLOOP_OK)
  {
    App_LatchPfcFault(APP_PFC_FAULT_INIT, APP_EVENT_INIT, status);
  }
  else
  {
    status = VOLOOP_PFC_SetValue(
      &s_pfc, APP_PFC_TARGET_BUS_VOLTAGE_V,
      APP_PFC_MAX_GRID_CURRENT_A);
    if (status != VOLOOP_OK)
    {
      App_LatchPfcFault(APP_PFC_FAULT_SET_VALUE,
                        APP_EVENT_SET_VALUE, status);
    }
  }

  status = VOLOOP_3phOffInv_Init(&s_inverter, &invInit);
  if (status != VOLOOP_OK)
  {
    App_LatchInvFault(APP_INV_FAULT_INIT, APP_EVENT_INIT, status);
  }

  AnalogOutput_Init();
  App_UpdateModulationDac();
  Encoder_Init();
  App_UpdatePfcSnapshot(NULL, NULL, VOLOOP_OK, APP_EVENT_NONE);
  App_UpdateInvSnapshot(NULL, NULL, VOLOOP_OK, APP_EVENT_NONE);
  Scheduler_Init();

  if (s_systemFault == APP_SYSTEM_FAULT_NONE)
  {
    s_sharedControlReady = 1U;
  }
  if ((s_sharedControlReady != 0U) &&
      (s_pfcAppFault == APP_PFC_FAULT_NONE))
  {
    s_pfcControlReady = 1U;
  }
  if ((s_sharedControlReady != 0U) &&
      (s_invAppFault == APP_INV_FAULT_NONE))
  {
    s_invControlReady = 1U;
  }

  while (1)
  {
    App_ServiceEncoder();
    App_ServiceSerialReport();
    App_ServiceDisplay();
  }
}
