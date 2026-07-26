#ifndef OLEDLL_H
#define OLEDLL_H

/**
 * @file oledll.h
 * @brief OLED I2C/DMA 底层传输驱动。
 *
 * @par 快速使用
 * 通常应优先使用 `oledgfx.h`。如果需要直接发送完整的 1 位图像帧：
 * @code
 * uint8_t frame[OLEDLL_BUFFER_SIZE] = {0};
 *
 * if (OLEDLL_Init() == OLEDLL_OK) {
 *     OLEDLL_WriteFrame(frame); // 将新帧提交给驱动
 * }
 *
 * OLEDLL_Update(); // 在主循环或周期任务中调用，推进异步 DMA 传输
 * @endcode
 *
 * @par 中断回调
 * I2C DMA 发送完成时调用 `OLEDLL_TxCpltCallback()`，I2C 出错时调用
 * `OLEDLL_ErrorCallback()`。
 *
 * @note 帧缓冲大小固定为 `OLEDLL_BUFFER_SIZE`，默认对应 128×64 单色屏。
 * @note 可在包含本头文件前重定义 `OLEDLL_HANDLE` 和 `OLEDLL_ADDR`。
 */

#include <stdint.h>

#ifndef OLEDLL_HANDLE
#define OLEDLL_HANDLE hi2c1
#endif

#ifndef OLEDLL_ADDR
#define OLEDLL_ADDR 0x78U
#endif

#ifndef OLEDLL_TIMEOUT
#define OLEDLL_TIMEOUT  10U
#endif

#ifndef OLEDLL_WIDTH
#define OLEDLL_WIDTH    128U
#endif

#ifndef OLEDLL_HEIGHT
#define OLEDLL_HEIGHT    64U
#endif

#ifndef OLEDLL_BUFFER_SIZE
#define OLEDLL_BUFFER_SIZE           ((OLEDLL_WIDTH * OLEDLL_HEIGHT) / 8U)
#endif

typedef enum {
    OLEDLL_OK = 0,
    OLEDLL_BUSY,
    OLEDLL_ERROR,
    OLEDLL_INVALID_PARAM
} OLEDLL_StatusTypeDef;

/**
 * @brief 初始化 OLED 控制器和内部三缓冲区。
 *
 * @return `OLEDLL_OK` 表示成功，`OLEDLL_ERROR` 表示 I2C 命令发送失败。
 *
 * @par 用法
 * 在 I2C 初始化完成后调用一次：`OLEDLL_Init();`
 *
 * @note 初始化过程包含 100 ms 阻塞延时。
 */
OLEDLL_StatusTypeDef OLEDLL_Init(void);

/**
 * @brief 提交一帧全黑画面。
 *
 * @return `OLEDLL_OK` 表示提交成功，`OLEDLL_ERROR` 表示驱动未初始化。
 *
 * @par 用法
 * 调用 `OLEDLL_Clear();` 后周期执行 `OLEDLL_Update()`，使屏幕清空。
 */
OLEDLL_StatusTypeDef OLEDLL_Clear(void);

/**
 * @brief 复制并提交一帧完整的单色图像。
 *
 * @param[in] buffer 指向至少 `OLEDLL_BUFFER_SIZE` 字节的帧数据。
 * @return
 * - `OLEDLL_OK`：帧已复制到内部缓冲区。
 * - `OLEDLL_INVALID_PARAM`：`buffer` 为 NULL。
 * - `OLEDLL_ERROR`：驱动未初始化或内部缓冲异常。
 *
 * @par 用法
 * `OLEDLL_WriteFrame(frame);` 提交后，再周期调用 `OLEDLL_Update()`。
 */
OLEDLL_StatusTypeDef OLEDLL_WriteFrame(const uint8_t* buffer);

/**
 * @brief 在总线空闲时启动一帧异步 I2C DMA 传输。
 *
 * @return
 * - `OLEDLL_OK`：没有待发送帧，或已成功启动传输。
 * - `OLEDLL_BUSY`：上一帧仍在发送。
 * - `OLEDLL_ERROR`：驱动未初始化或 DMA 启动失败。
 *
 * @par 用法
 * 在主循环或周期任务中持续调用：`(void)OLEDLL_Update();`
 */
OLEDLL_StatusTypeDef OLEDLL_Update(void);

/**
 * @brief 推进 OLED 的窗口命令和帧数据 DMA 发送状态。
 *
 * @par 用法
 * 在确认回调来自 `OLEDLL_HANDLE` 后，于 `HAL_I2C_MemTxCpltCallback()` 中调用
 * `OLEDLL_TxCpltCallback();`
 *
 * @note 该函数用于中断回调，普通应用流程不应直接调用。
 */
void OLEDLL_TxCpltCallback(void);

/**
 * @brief 终止当前 OLED 发送状态并记录 I2C 错误。
 *
 * @par 用法
 * 在确认回调来自 `OLEDLL_HANDLE` 后，于 `HAL_I2C_ErrorCallback()` 中调用
 * `OLEDLL_ErrorCallback();`
 *
 * @note 该函数用于中断回调，普通应用流程不应直接调用。
 */
void OLEDLL_ErrorCallback(void);

#endif
