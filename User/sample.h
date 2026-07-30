#ifndef SAMPLE_H
#define SAMPLE_H

/**
 * @file sample.h
 * @brief ADC 多通道 DMA 采样驱动。
 *
 * @par 快速使用
 * 使用前先完成 ADC、DMA 和采样 GPIO 的 CubeMX 初始化：
 * @code
 * if (Sample_Init() == SAMPLE_OK) {
 *     uint16_t raw = Sample_GetRaw(Sample_CH1);
 *     float pinV   = Sample_GetPinVoltage(Sample_CH1);
 *     float inputV = Sample_GetTheoreticalVoltage(Sample_CH1);
 * }
 * @endcode
 *
 * `Sample_Init()` 会校准 ADC 并启动 DMA，之后可随时读取最近一次采样结果。
 *
 * @note `Sample_GetPinVoltage()` 返回 ADC 引脚电压。
 * @note 理论电压/电流换算包含当前电路的固定比例，只应对相应采样通道使用。
 */

#include <stdint.h>

#define SAMPLE_VoltageReference (2.92f)
#define SAMPLE_ADCResolution (4096U)

typedef enum {
    Sample_CH1 = 0,
    Sample_CH2,
    Sample_CH3,
    // Sample_CH4,
    Sample_CH7,
    Sample_CH8, 
    Sample_CH9,
    Sample_CH12,
    Sample_CH15,
    Sample_ChannelCount
} Sample_ChannelTypeDef;

typedef enum {
    SAMPLE_OK = 0,
    SAMPLE_BUSY,
    SAMPLE_ERROR,
    SAMPLE_INVALID_PARAM,
    SAMPLE_TIMEOUT
} SAMPLE_StatusTypeDef;


/**
 * @brief 校准 ADC、读取内部参考并启动三个 ADC 的 DMA 采样。
 *
 * @return
 * - `SAMPLE_OK`：初始化并启动成功。
 * - `SAMPLE_TIMEOUT`：等待内部参考转换超时。
 * - `SAMPLE_ERROR`：ADC 校准、启动或 DMA 启动失败。
 *
 * @par 用法
 * 在 ADC 和 DMA 的 CubeMX 初始化完成后调用：`Sample_Init();`
 */
SAMPLE_StatusTypeDef Sample_Init(void);

/**
 * @brief 获取指定通道最近一次 ADC 原始采样值。
 *
 * @param[in] channel 要读取的 `Sample_CHx` 通道。
 * @return 12 位原始采样值；通道无效时返回 0。
 *
 * @par 用法
 * `uint16_t raw = Sample_GetRaw(Sample_CH1);`
 */
uint16_t Sample_GetRaw(Sample_ChannelTypeDef channel);

/**
 * @brief 将指定通道原始值换算为 ADC 引脚电压。
 *
 * @param[in] channel 要读取的 `Sample_CHx` 通道。
 * @return ADC 引脚电压，单位为伏特（V）；通道无效时返回 0.0f。
 *
 * @par 用法
 * `float pin_voltage = Sample_GetPinVoltage(Sample_CH1);`
 */
float Sample_GetPinVoltage(Sample_ChannelTypeDef channel);

/**
 * @brief 按当前电压采样电路比例换算被测电压。
 *
 * @param[in] channel 与电压采样电路连接的 `Sample_CHx` 通道。
 * @return 理论被测电压，单位为伏特（V）；通道无效时返回 0.0f。
 *
 * @par 用法
 * `float voltage = Sample_GetTheoreticalVoltage(Sample_CH1);`
 *
 * @note 换算公式包含 1.65 V 偏置和固定比例 62.6。
 */
float Sample_GetTheoreticalVoltage(Sample_ChannelTypeDef channel);

/**
 * @brief 按当前电流采样电路比例换算被测电流。
 *
 * @param[in] channel 与电流采样电路连接的 `Sample_CHx` 通道。
 * @return 理论被测电流，单位为安培（A）；通道无效时返回 0.0f。
 *
 * @par 用法
 * `float current = Sample_GetTheoreticalCurrent(Sample_CH2);`
 *
 * @note 换算公式包含 1.65 V 偏置和固定比例 3.049。
 */
float Sample_GetTheoreticalCurrent(Sample_ChannelTypeDef channel);
float Sample_GetTheoreticalCurrent10mOhm(Sample_ChannelTypeDef channel);
// float Sample_GetActualVoltage(Sample_ChannelTypeDef channel);


#endif
