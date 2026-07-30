#ifndef __PWM_H
#define __PWM_H

/**
 * @file PWM.h
 * @brief HRTIM 互补 PWM 输出驱动。
 *
 * @par 快速使用
 * 使用前先完成 HRTIM 和对应 GPIO 的 CubeMX 初始化，然后配置、设置占空比并开启输出：
 * @code
 * if (PWM_Init(PWM_TIMERA) == HAL_OK) {
 *     PWM_SetDutyCycle(PWM_TIMERA, 0.50f);
 *     PWM_Start(PWM_TIMERA);
 * }
 *
 * PWM_Stop(PWM_TIMERA);   // 立即关闭该定时器的两路输出
 * PWM_DeInit(PWM_TIMERA); // 不再使用时停止计数器
 * @endcode
 *
 * @note `PWM_SetDutyCycle()` 的输入范围为 0.0～1.0，驱动会将其限制在
 *       `PWM_MINDUTY`～`PWM_MAXDUTY`。
 * @warning PWM 会驱动功率器件。使能输出前必须确认死区、极性、保护逻辑和负载安全。
 */

#include <stdint.h>
#include "main.h"
#include "hrtim.h"

#define PWM_TIMER hhrtim1
#define PWM_MINDUTY 0.05f
#define PWM_MAXDUTY 0.95f
/*
 * HRTIM clock = 170 MHz, high-resolution multiplier = 16, up/down mode:
 * fPWM = 170 MHz * 16 / (2 * 27200) = 50 kHz.
 */
#define PWM_TIMER_PRESCALER HRTIM_PRESCALERRATIO_MUL16
#define PWM_TIMER_PERIOD 27200U
#define PWM_DEFAULT_CMPARE 13600U
#define PWM_DEADTIME_PRESCALER HRTIM_TIMDEADTIME_PRESCALERRATIO_MUL8
#define PWM_DEADTIME_RISING_VALUE 10U
#define PWM_DEADTIME_FALLING_VALUE 10U

/** @brief 本驱动支持的 HRTIM 子定时器编号。 */
typedef enum {
	PWM_TIMERA = 0U,
	PWM_TIMERB = 1U,
	PWM_TIMERC = 2U,
	PWM_TIMERD = 3U,
	PWM_TIMERE = 4U,
	PWM_TIMERF = 5U,
	PWM_TIMER_COUNT
} PWM_TimerIdTypeDef;

extern const uint32_t pwm_hal_timer_ids[PWM_TIMER_COUNT];
extern const uint32_t pwm_hal_timer_indexes[PWM_TIMER_COUNT];
extern const uint32_t pwm_output1s[PWM_TIMER_COUNT];
extern const uint32_t pwm_output2s[PWM_TIMER_COUNT];
extern const uint32_t pwm_delayed_protection_modes[PWM_TIMER_COUNT];

/**
 * @brief 配置并启动指定 HRTIM 子定时器的计数器。
 *
 * @param[in] Timer 要初始化的 `PWM_TIMERA`～`PWM_TIMERF`。
 * @return `HAL_OK` 表示成功；参数无效或 HAL 配置失败时返回对应错误状态。
 *
 * @par 用法
 * `if (PWM_Init(PWM_TIMERA) == HAL_OK) { PWM_SetDutyCycle(PWM_TIMERA, 0.5f); }`
 *
 * @note 首次调用会同时启动 HRTIM 主计数器，但不会使能 PWM 输出引脚；
 *       输出需另行调用 `PWM_Start()`。
 */
HAL_StatusTypeDef PWM_Init(PWM_TimerIdTypeDef Timer);

/**
 * @brief 停止指定 HRTIM 子定时器的计数器。
 *
 * @param[in] Timer 要停止的 `PWM_TIMERA`～`PWM_TIMERF`。
 * @return `HAL_OK` 表示成功；参数无效或 HAL 停止失败时返回对应错误状态。
 *
 * @par 用法
 * 先调用 `PWM_Stop(PWM_TIMERA);` 关闭输出，再调用 `PWM_DeInit(PWM_TIMERA);`
 * 停止计数器。
 *
 * @note 最后一个已启动的子定时器停止后，本函数也会停止主计数器。
 */
HAL_StatusTypeDef PWM_DeInit(PWM_TimerIdTypeDef Timer);

/**
 * @brief 单独启动 HRTIM 主计数器及其中断。
 *
 * @return `HAL_OK` 表示成功，否则返回 HAL 错误状态。
 *
 * @par 用法
 * 一般由 `PWM_Init()` 自动调用；仅在高级控制流程中使用
 * `PWM_MasterStart();`。
 */
HAL_StatusTypeDef PWM_MasterStart(void);

/**
 * @brief 单独停止 HRTIM 主计数器及其中断。
 *
 * @return `HAL_OK` 表示成功，否则返回 HAL 错误状态。
 *
 * @par 用法
 * 一般由 `PWM_DeInit()` 自动调用；仅在所有输出和子定时器已停止后使用
 * `PWM_MasterStop();`。
 */
HAL_StatusTypeDef PWM_MasterStop(void);

/**
 * @brief 使能指定子定时器的两路互补 PWM 输出。
 *
 * @param[in] Timer 已通过 `PWM_Init()` 初始化的定时器编号。
 *
 * @par 用法
 * 设置占空比后调用：`PWM_Start(PWM_TIMERA);`
 *
 * @warning 本函数不检查参数和 HAL 返回值；`Timer` 必须小于 `PWM_TIMER_COUNT`。
 */
static inline void PWM_Start(PWM_TimerIdTypeDef Timer){
	HAL_HRTIM_WaveformOutputStart(&PWM_TIMER, pwm_output1s[Timer]);
	HAL_HRTIM_WaveformOutputStart(&PWM_TIMER, pwm_output2s[Timer]);
}

/**
 * @brief 关闭指定子定时器的两路互补 PWM 输出。
 *
 * @param[in] Timer 要关闭输出的定时器编号。
 *
 * @par 用法
 * 需要立即关闭功率输出时调用：`PWM_Stop(PWM_TIMERA);`
 *
 * @warning 本函数不检查参数和 HAL 返回值；`Timer` 必须小于 `PWM_TIMER_COUNT`。
 */
static inline void PWM_Stop(PWM_TimerIdTypeDef Timer){
	HAL_HRTIM_WaveformOutputStop(&PWM_TIMER, pwm_output1s[Timer]);
	HAL_HRTIM_WaveformOutputStop(&PWM_TIMER, pwm_output2s[Timer]);
}

/**
 * @brief 直接写入指定子定时器的 CMP1 原始比较值。
 *
 * @param[in] Timer 已初始化的定时器编号。
 * @param[in] compare CMP1 原始值，通常应在 0～当前周期值之间。
 *
 * @par 用法
 * `PWM_SetCompareRaw(PWM_TIMERA, 13600U);`
 *
 * @warning 本函数不限制 `compare`，也不检查 `Timer` 是否有效。
 */
static inline void PWM_SetCompareRaw(PWM_TimerIdTypeDef Timer, uint16_t compare){
	HRTIM1->sTimerxRegs[pwm_hal_timer_indexes[Timer]].CMP1xR = compare;
}

/**
 * @brief 按比例设置指定子定时器的 PWM 占空比。
 *
 * @param[in] Timer 已初始化的定时器编号。
 * @param[in] dutyCycle 目标占空比，1.0f 表示 100%。
 *
 * @par 用法
 * `PWM_SetDutyCycle(PWM_TIMERA, 0.50f);` 设置 50% 占空比。
 *
 * @note 输入会限制到 `PWM_MINDUTY`～`PWM_MAXDUTY`；如需关闭输出，
 *       应调用 `PWM_Stop()`，不要把占空比设为 0。
 * @warning 本函数不检查 `Timer` 是否有效。
 */
static inline void PWM_SetDutyCycle(PWM_TimerIdTypeDef Timer, float dutyCycle){
	if (dutyCycle < PWM_MINDUTY) {
		dutyCycle = PWM_MINDUTY;
	} else if (dutyCycle > PWM_MAXDUTY) {
		dutyCycle = PWM_MAXDUTY;
	}

	PWM_SetCompareRaw(Timer, (uint16_t)(dutyCycle * (__HAL_HRTIM_GETPERIOD(&PWM_TIMER, pwm_hal_timer_indexes[Timer]) + 1)));
}

#endif
