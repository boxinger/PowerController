#ifndef ANALOGOUTPUT_H
#define ANALOGOUTPUT_H

/**
 * @file analogOutput.h
 * @brief DAC 模拟电压输出驱动。
 *
 * @par 快速使用
 * 使用前先由 CubeMX 生成的代码完成 DAC 初始化（例如 `MX_DAC1_Init()`），
 * 然后初始化本驱动并设置输出值：
 * @code
 * AnalogOutput_Init();
 * AnalogOutput_SetVoltage(1.50f);  // 按伏特设置，自动限制在有效范围内
 * // 或者：
 * AnalogOutput_SetRawValue(2048U); // 直接设置 12 位 DAC 原始值
 * @endcode
 *
 * @note `AnalogOutput_SetVoltage()` 使用 `AnalogOutput_VoltageReference`
 *       作为满量程参考电压。
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AnalogOutput_VoltageReference (2.92f)
#define AnalogOutput_DACResolution (4096U)
#define AnalogOutput_DACMaxRawValue (AnalogOutput_DACResolution - 1U)

/**
 * @brief 启动 DAC 通道并将输出初始化为 0。
 *
 * @par 用法
 * 在 `MX_DAC1_Init()` 之后调用一次：`AnalogOutput_Init();`
 *
 * @note 重复调用不会重复初始化。若 HAL 启动或写入失败，函数会直接返回。
 */
void AnalogOutput_Init(void);

/**
 * @brief 按 12 位原始值设置 DAC 输出。
 *
 * @param[in] rawValue DAC 原始值；超过 `AnalogOutput_DACMaxRawValue` 时自动取最大值。
 *
 * @par 用法
 * `AnalogOutput_SetRawValue(2048U);` 可设置约一半满量程的输出。
 *
 * @note 必须先成功调用 `AnalogOutput_Init()`；未初始化时本函数不执行写入。
 */
void AnalogOutput_SetRawValue(uint16_t rawValue);

/**
 * @brief 按目标电压设置 DAC 输出。
 *
 * @param[in] voltage 目标电压，单位为伏特（V）。
 *
 * @par 用法
 * `AnalogOutput_SetVoltage(1.50f);` 可请求输出 1.50 V。
 *
 * @note 小于等于 0 V 时输出 0；超过参考电压时限制为满量程。
 */
void AnalogOutput_SetVoltage(float voltage);

#ifdef __cplusplus
}
#endif

#endif /* ANALOGOUTPUT_H */
