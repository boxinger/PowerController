#ifndef BUTTON_AND_LED_H
#define BUTTON_AND_LED_H

/**
 * @file buttonAndLED.h
 * @brief 板载按键读取与 LED 控制接口。
 *
 * @par 快速使用
 * 使用前先调用 CubeMX 生成的 `MX_GPIO_Init()`。本驱动不需要额外初始化：
 * @code
 * if (Button_GetButton1State()) {
 *     LED_SetLED1State(1U); // 点亮 LED1
 * } else {
 *     LED_SetLED1State(0U); // 熄灭 LED1
 * }
 * @endcode
 *
 * @note 按键接口在按下时返回 `1U`，松开时返回 `0U`。
 * @note LED 接口传入 `1U` 表示点亮，传入 `0U` 表示熄灭。
 * @warning 本驱动只读取按键电平，不包含按键消抖处理。
 */

#include <stdint.h>
#include "main.h"

/**
 * @brief 读取按键 1 的当前状态。
 *
 * @return `1U` 表示按下，`0U` 表示松开。
 *
 * @par 用法
 * 使用 `if (Button_GetButton1State())` 判断按键 1 是否按下。
 */
static inline uint8_t Button_GetButton1State(void){
    return (uint8_t)(HAL_GPIO_ReadPin(Button1_GPIO_Port, Button1_Pin) == GPIO_PIN_RESET);
}

/**
 * @brief 读取按键 2 的当前状态。
 *
 * @return `1U` 表示按下，`0U` 表示松开。
 *
 * @par 用法
 * 使用 `if (Button_GetButton2State())` 判断按键 2 是否按下。
 */
static inline uint8_t Button_GetButton2State(void){
    return (uint8_t)(HAL_GPIO_ReadPin(Button2_GPIO_Port, Button2_Pin) == GPIO_PIN_RESET);
}

/**
 * @brief 读取按键 3 的当前状态。
 *
 * @return `1U` 表示按下，`0U` 表示松开。
 *
 * @par 用法
 * 使用 `if (Button_GetButton3State())` 判断按键 3 是否按下。
 */
static inline uint8_t Button_GetButton3State(void){
    return (uint8_t)(HAL_GPIO_ReadPin(Button3_GPIO_Port, Button3_Pin) == GPIO_PIN_RESET);
}

/**
 * @brief 读取按键 4 的当前状态。
 *
 * @return `1U` 表示按下，`0U` 表示松开。
 *
 * @par 用法
 * 使用 `if (Button_GetButton4State())` 判断按键 4 是否按下。
 */
static inline uint8_t Button_GetButton4State(void){
    return (uint8_t)(HAL_GPIO_ReadPin(Button4_GPIO_Port, Button4_Pin) == GPIO_PIN_RESET);
}

/**
 * @brief 读取旋转编码器按键的当前状态。
 *
 * @return `1U` 表示按下，`0U` 表示松开。
 *
 * @par 用法
 * 使用 `if (Button_GetEncoderButtonState())` 判断编码器按键是否按下。
 */
static inline uint8_t Button_GetEncoderButtonState(void){
    return (uint8_t)(HAL_GPIO_ReadPin(Encoder_button_GPIO_Port, Encoder_button_Pin) == GPIO_PIN_RESET);
}

/**
 * @brief 设置 LED1 的亮灭状态。
 *
 * @param[in] state 非 0 点亮 LED1，0 熄灭 LED1。
 *
 * @par 用法
 * `LED_SetLED1State(1U);` 点亮，`LED_SetLED1State(0U);` 熄灭。
 */
static inline void LED_SetLED1State(uint8_t state){
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, state ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/**
 * @brief 设置 LED2 的亮灭状态。
 *
 * @param[in] state 非 0 点亮 LED2，0 熄灭 LED2。
 *
 * @par 用法
 * `LED_SetLED2State(1U);` 点亮，`LED_SetLED2State(0U);` 熄灭。
 */
static inline void LED_SetLED2State(uint8_t state){
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, state ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/**
 * @brief 设置 LED3 的亮灭状态。
 *
 * @param[in] state 非 0 点亮 LED3，0 熄灭 LED3。
 *
 * @par 用法
 * `LED_SetLED3State(1U);` 点亮，`LED_SetLED3State(0U);` 熄灭。
 */
static inline void LED_SetLED3State(uint8_t state){
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, state ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/**
 * @brief 设置 LED4 的亮灭状态。
 *
 * @param[in] state 非 0 点亮 LED4，0 熄灭 LED4。
 *
 * @par 用法
 * `LED_SetLED4State(1U);` 点亮，`LED_SetLED4State(0U);` 熄灭。
 */
static inline void LED_SetLED4State(uint8_t state){
    HAL_GPIO_WritePin(LED4_GPIO_Port, LED4_Pin, state ? GPIO_PIN_RESET : GPIO_PIN_SET);
}


#endif
