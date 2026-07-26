#ifndef OLEDGFX_H
#define OLEDGFX_H

/**
 * @file oledgfx.h
 * @brief OLED 图形、字符与数字显示接口。
 *
 * @par 快速使用
 * 使用前先完成 I2C 初始化（默认使用 `hi2c1`），然后写入帧缓冲并提交：
 * @code
 * if (OLEDGFX_Init() == OLEDGFX_OK) {
 *     OLEDGFX_Clear();
 *     OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1,
 *                        "Hello", OLEDGFX_Clip);
 *     OLEDGFX_Submit();
 * }
 *
 * // 在主循环或周期任务中调用，启动/推进异步 DMA 刷屏
 * OLEDGFX_Update();
 * @endcode
 *
 * @par 中断回调
 * I2C DMA 发送完成时调用 `OLEDGFX_TxCpltCallback()`，I2C 出错时调用
 * `OLEDGFX_ErrorCallback()`；可参考工程中的 `App/irq_router.c`。
 *
 * @note 绘图函数只修改本地帧缓冲；调用 `OLEDGFX_Submit()` 后，
 *       仍需周期调用 `OLEDGFX_Update()` 才会发送到屏幕。
 */

#include <stdint.h>
#include "oledll.h"

#define OLEDGFX_WIDTH OLEDLL_WIDTH
#define OLEDGFX_HEIGHT OLEDLL_HEIGHT
#define OLEDGFX_FRAME_BYTES (OLEDGFX_WIDTH * OLEDGFX_HEIGHT / 8U)

#define OLEDGFX_CHAR_WIDTH 8U
#define OLEDGFX_CHAR_HEIGHT 16U

#define OLEDGFX_DEFAULT_FLOAT_WIDTH 6U
#define OLEDGFX_DEFAULT_FLOAT_PRECISION 2U

typedef enum {
    OLEDGFX_OK = 0,
    OLEDGFX_BUSY,
    OLEDGFX_ERROR,
    OLEDGFX_INVALID_PARAM
} OLEDGFX_StatusTypeDef;

typedef enum {
	OLEDGFX_Clip = 0U,
	OLEDGFX_Wrap
} OLEDGFX_TextModeTypeDef;

/**
 * @brief 初始化 OLED 底层驱动并清空本地图形帧缓冲。
 *
 * @return `OLEDGFX_OK` 表示成功；其余值表示总线忙、参数无效或底层错误。
 *
 * @par 用法
 * 在 `MX_I2C1_Init()` 之后调用：`OLEDGFX_Init();`
 */
OLEDGFX_StatusTypeDef OLEDGFX_Init(void);

/**
 * @brief 清空本地图形帧缓冲。
 *
 * @return 固定返回 `OLEDGFX_OK`。
 *
 * @par 用法
 * 调用 `OLEDGFX_Clear();` 后还需执行 `OLEDGFX_Submit()` 和
 * `OLEDGFX_Update()`，屏幕才会显示空白帧。
 */
OLEDGFX_StatusTypeDef OLEDGFX_Clear(void);

/**
 * @brief 将当前图形帧缓冲提交给 OLED 底层发送队列。
 *
 * @return `OLEDGFX_OK` 表示提交成功；其余值表示底层状态异常。
 *
 * @par 用法
 * 完成一帧绘制后调用：`OLEDGFX_Submit();`
 *
 * @note 本函数只提交帧，实际 DMA 发送由 `OLEDGFX_Update()` 启动。
 */
OLEDGFX_StatusTypeDef OLEDGFX_Submit(void);

/**
 * @brief 启动或推进一次异步 OLED DMA 刷屏。
 *
 * @return
 * - `OLEDGFX_OK`：没有待发送帧，或已成功启动发送。
 * - `OLEDGFX_BUSY`：上一帧仍在发送。
 * - `OLEDGFX_ERROR`：驱动未初始化或 I2C 启动失败。
 *
 * @par 用法
 * 在主循环或周期任务中持续调用：`(void)OLEDGFX_Update();`
 */
static inline OLEDGFX_StatusTypeDef OLEDGFX_Update(void){
    return (OLEDGFX_StatusTypeDef)OLEDLL_Update();
}

#define OLEDGFX_LINE_1 0U
#define OLEDGFX_LINE_2 16U
#define OLEDGFX_LINE_3 32U
#define OLEDGFX_LINE_4 48U

#define OLEDGFX_COL_1 0U
#define OLEDGFX_COL_2 8U
#define OLEDGFX_COL_3 16U
#define OLEDGFX_COL_4 24U
#define OLEDGFX_COL_5 32U
#define OLEDGFX_COL_6 40U
#define OLEDGFX_COL_7 48U
#define OLEDGFX_COL_8 56U
#define OLEDGFX_COL_9 64U
#define OLEDGFX_COL_10 72U
#define OLEDGFX_COL_11 80U
#define OLEDGFX_COL_12 88U
#define OLEDGFX_COL_13 96U
#define OLEDGFX_COL_14 104U
#define OLEDGFX_COL_15 112U
#define OLEDGFX_COL_16 120U

/**
 * @brief 在本地帧缓冲中设置或清除一个像素。
 *
 * @param[in] x 横坐标，单位为像素，范围为 0～`OLEDGFX_WIDTH - 1`。
 * @param[in] y 纵坐标，单位为像素，范围为 0～`OLEDGFX_HEIGHT - 1`。
 * @param[in] on 非 0 点亮像素，0 清除像素。
 *
 * @par 用法
 * `OLEDGFX_DrawPoint(10U, 20U, 1U);`
 *
 * @note 超出屏幕范围的坐标会被忽略。
 */
void OLEDGFX_DrawPoint(uint16_t x, uint16_t y, uint8_t on);

/**
 * @brief 在本地帧缓冲中绘制一个 8×16 ASCII 字符。
 *
 * @param[in] x 字符左上角横坐标，单位为像素。
 * @param[in] y 字符左上角纵坐标，单位为像素。
 * @param[in] c 要显示的 ASCII 字符。
 *
 * @par 用法
 * `OLEDGFX_ShowChar(OLEDGFX_COL_1, OLEDGFX_LINE_1, 'A');`
 *
 * @note 不可显示的字符会按空格处理，超出屏幕的像素会被裁剪。
 */
void OLEDGFX_ShowChar(uint16_t x, uint16_t y, char c);

/**
 * @brief 在本地帧缓冲中绘制以 `\0` 结尾的字符串。
 *
 * @param[in] x 首字符左上角横坐标，单位为像素。
 * @param[in] y 首字符左上角纵坐标，单位为像素。
 * @param[in] str 要显示的字符串；为 NULL 时不执行绘制。
 * @param[in] mode `OLEDGFX_Clip` 表示行末截断，`OLEDGFX_Wrap` 表示自动换行。
 *
 * @par 用法
 * `OLEDGFX_ShowString(OLEDGFX_COL_1, OLEDGFX_LINE_1, "READY", OLEDGFX_Clip);`
 */
void OLEDGFX_ShowString(uint16_t x,
						uint16_t y,
						const char* str,
						OLEDGFX_TextModeTypeDef mode);

/**
 * @brief 以十进制无符号格式绘制整数。
 *
 * @param[in] x 显示起点横坐标，单位为像素。
 * @param[in] y 显示起点纵坐标，单位为像素。
 * @param[in] number 要显示的无符号整数。
 * @param[in] length 最少显示位数，不足时在左侧补 0；有效范围为 1～10。
 *
 * @par 用法
 * `OLEDGFX_ShowNum(OLEDGFX_COL_1, OLEDGFX_LINE_2, 25U, 4U);` 显示 `0025`。
 */
void OLEDGFX_ShowNum(uint16_t x, uint16_t y, uint32_t number, uint8_t length);

/**
 * @brief 以十进制有符号格式绘制整数。
 *
 * @param[in] x 显示起点横坐标，单位为像素。
 * @param[in] y 显示起点纵坐标，单位为像素。
 * @param[in] number 要显示的有符号整数。
 * @param[in] length 数值部分的最少位数，不包含负号。
 *
 * @par 用法
 * `OLEDGFX_ShowSignedNum(OLEDGFX_COL_1, OLEDGFX_LINE_2, -25, 3U);`
 * 显示 `-025`。
 */
void OLEDGFX_ShowSignedNum(uint16_t x, uint16_t y, int32_t number, uint8_t length);

/**
 * @brief 以大写十六进制格式绘制无符号整数。
 *
 * @param[in] x 显示起点横坐标，单位为像素。
 * @param[in] y 显示起点纵坐标，单位为像素。
 * @param[in] number 要显示的数值。
 * @param[in] length 最少显示位数，不足时在左侧补 0；有效范围为 1～8。
 *
 * @par 用法
 * `OLEDGFX_ShowHexNum(OLEDGFX_COL_1, OLEDGFX_LINE_2, 0x2AU, 4U);`
 * 显示 `002A`，不自动添加 `0x` 前缀。
 */
void OLEDGFX_ShowHexNum(uint16_t x, uint16_t y, uint32_t number, uint8_t length);

/**
 * @brief 按指定整数宽度和小数位数绘制浮点数。
 *
 * @param[in] x 显示起点横坐标，单位为像素。
 * @param[in] y 显示起点纵坐标，单位为像素。
 * @param[in] number 要显示的浮点数。
 * @param[in] width 整数部分的最少位数，不足时在左侧补 0；最大为 10。
 * @param[in] precision 小数位数，最大为 6。
 *
 * @par 用法
 * `OLEDGFX_ShowFloat(OLEDGFX_COL_1, OLEDGFX_LINE_2, 3.14f, 1U, 2U);`
 * 显示 `3.14`。
 */
void OLEDGFX_ShowFloat(uint16_t x,
						uint16_t y,
						float number,
						uint8_t width,
						uint8_t precision);

/**
 * @brief 将 I2C DMA 发送完成事件转交给 OLED 状态机。
 *
 * @par 用法
 * 在确认回调来自 `OLEDLL_HANDLE` 后，于 `HAL_I2C_MemTxCpltCallback()` 中调用
 * `OLEDGFX_TxCpltCallback();`
 *
 * @note 该函数用于中断回调，普通应用流程不应直接调用。
 */
static inline void OLEDGFX_TxCpltCallback(void){
    OLEDLL_TxCpltCallback();
}

/**
 * @brief 将 I2C 错误事件转交给 OLED 状态机。
 *
 * @par 用法
 * 在确认回调来自 `OLEDLL_HANDLE` 后，于 `HAL_I2C_ErrorCallback()` 中调用
 * `OLEDGFX_ErrorCallback();`
 *
 * @note 该函数用于中断回调，普通应用流程不应直接调用。
 */
static inline void OLEDGFX_ErrorCallback(void){
    OLEDLL_ErrorCallback();
}

#endif
