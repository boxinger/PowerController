#ifndef ENCODER_H
#define ENCODER_H

/**
 * @file encoder.h
 * @brief 定时器正交编码器驱动。
 *
 * @par 快速使用
 * 使用前先调用 CubeMX 生成的定时器初始化函数（默认是 `MX_TIM3_Init()`）：
 * @code
 * Encoder_Init();
 *
 * int16_t position = Encoder_GetCount(); // 获取按比例换算后的累计位置
 * int16_t change   = Encoder_PopCount(); // 获取本次增量，并保留不足一个刻度的余数
 *
 * Encoder_Clear();  // 计数清零
 * Encoder_DeInit(); // 不再使用时停止编码器
 * @endcode
 *
 * @note 可在包含本头文件前定义 `ENCODER_HANDLE`、`ENCODER_COUNT_SCALE`
 *       和 `ENCODER_POLARITY`，分别修改定时器、每刻度计数和方向。
 */

#include <stdint.h>

#ifndef ENCODER_HANDLE
#define ENCODER_HANDLE htim3
#endif

#ifndef ENCODER_COUNT_SCALE
#define ENCODER_COUNT_SCALE 4U
#endif

#ifndef ENCODER_POLARITY
#define ENCODER_POLARITY -1
#endif

/**
 * @brief 启动编码器定时器并将计数器清零。
 *
 * @par 用法
 * 在 `MX_TIM3_Init()` 之后调用一次：`Encoder_Init();`
 *
 * @note 若 `ENCODER_COUNT_SCALE` 为 0 或 HAL 启动失败，驱动保持未初始化状态。
 */
void Encoder_Init();

/**
 * @brief 停止编码器定时器并释放驱动状态。
 *
 * @par 用法
 * 不再读取编码器时调用：`Encoder_DeInit();`
 *
 * @note 未初始化时调用不会执行任何操作。
 */
void Encoder_DeInit(void);

/**
 * @brief 获取定时器中的原始编码器计数。
 *
 * @return 当前 16 位有符号原始计数；驱动未初始化时返回 0。
 *
 * @par 用法
 * `int16_t raw = Encoder_GetCountRaw();`
 */
int16_t Encoder_GetCountRaw(void);

/**
 * @brief 获取经过方向和刻度换算后的累计计数。
 *
 * @return `ENCODER_POLARITY * 原始计数 / ENCODER_COUNT_SCALE`。
 *
 * @par 用法
 * `int16_t position = Encoder_GetCount();`
 */
int16_t Encoder_GetCount(void);

/**
 * @brief 直接设置定时器的原始编码器计数。
 *
 * @param[in] count 要写入定时器计数器的原始计数值。
 *
 * @par 用法
 * `Encoder_SetCount(100);` 将原始计数设为 100。
 *
 * @note 参数不会进行 `ENCODER_COUNT_SCALE` 或 `ENCODER_POLARITY` 换算。
 */
void Encoder_SetCount(int16_t count);

/**
 * @brief 将编码器原始计数清零。
 *
 * @par 用法
 * 需要重新设置位置基准时调用：`Encoder_Clear();`
 */
void Encoder_Clear(void);

/**
 * @brief 取出本次累计的整刻度增量。
 *
 * @return 经过 `ENCODER_COUNT_SCALE` 和 `ENCODER_POLARITY` 换算后的增量；
 *         未初始化或不足一个刻度时返回 0。
 *
 * @par 用法
 * 在周期任务中调用 `int16_t delta = Encoder_PopCount();` 获取相对变化量。
 *
 * @note 函数会消费完整刻度，只把不足一个刻度的原始余数留在计数器中。
 */
int16_t Encoder_PopCount(void);

#endif
