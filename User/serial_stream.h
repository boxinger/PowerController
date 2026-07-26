/**
 * @file serial_stream.h
 * @brief 单实例、全异步、DMA 驱动的 UART 字节流模块公共接口。
 *
 * @details
 * 本模块面向 STM32G4 + STM32 HAL，向上层提供与协议无关的串行字节流接口。
 * 模块内部独占一个 UART 外设及其 TX/RX DMA：
 *
 * @code
 * TX:
 *   多个主循环/中断生产者
 *          |
 *          v
 *   软件 TX 环形缓冲区
 *          |
 *          v
 *   Normal DMA -> UART
 *
 * RX:
 *   UART -> Circular DMA 工作缓冲区
 *          |
 *          v
 *   软件 RX 环形缓冲区
 *          |
 *          v
 *   单一协议解析器消费者
 * @endcode
 *
 * 设计约束：
 * - 仅支持一个模块实例。
 * - 不使用动态内存；所有缓冲区均在 serial_stream.c 内静态分配。
 * - TX DMA 必须配置为 Normal 模式。
 * - RX DMA 必须配置为 Circular 模式。
 * - 外部代码不得绕过本模块直接启动、停止或中止同一个 UART 的 DMA 收发。
 * - TX 写入支持主循环和普通可屏蔽中断中的多生产者调用。
 * - RX 读取接口只能由一个消费者上下文调用，通常为主循环中的协议解析器。
 * - 不保证 NMI、HardFault 或多核环境下的并发安全。
 *
 * CubeMX 建议配置：
 *
 * TX DMA:
 * - Direction: Memory to Peripheral
 * - Mode: Normal
 * - Peripheral increment: Disabled
 * - Memory increment: Enabled
 * - Peripheral/Memory data width: Byte
 * - DMA IRQ: Enabled
 *
 * RX DMA:
 * - Direction: Peripheral to Memory
 * - Mode: Circular
 * - Peripheral increment: Disabled
 * - Memory increment: Enabled
 * - Peripheral/Memory data width: Byte
 * - DMA HT/TC IRQ: Enabled
 * - UART global IRQ: Enabled，用于 IDLE 事件
 *
 * 初始化顺序建议：
 *
 * @code
 * serial_stream_init(&huart1);
 * irq_router_register(...);
 * serial_stream_start();
 * @endcode
 *
 * @warning
 * `serial_stream_try_write()` 返回成功，仅表示数据已经完整复制到软件 TX
 * 环形缓冲区；不表示 DMA 已经启动，也不表示数据已经从 UART 引脚发出。
 */

#ifndef SERIAL_STREAM_H
#define SERIAL_STREAM_H

/**
 * @par 快速使用
 * 使用前需将 UART TX DMA 配置为 Normal 模式、RX DMA 配置为 Circular 模式，
 * 并开启 DMA 与 UART 中断。完成 CubeMX 的 UART/DMA 初始化后：
 * @code
 * if (serial_stream_init(&huart1) == SERIAL_STATUS_OK) {
 *     serial_stream_start();
 * }
 *
 * static const char message[] = "Hello\r\n";
 * serial_stream_try_write(message, sizeof(message) - 1U);
 *
 * uint8_t received[32];
 * size_t received_size;
 * serial_stream_read(received, sizeof(received), &received_size);
 * @endcode
 *
 * @par 中断回调
 * 需要在对应 HAL 回调中转发 TX 完成、RX 事件、UART 错误及 DMA 错误：
 * `serial_stream_irq_tx_complete()`、`serial_stream_irq_rx_event()`、
 * `serial_stream_irq_uart_error()`、`serial_stream_irq_tx_dma_error()` 和
 * `serial_stream_irq_rx_dma_error()`。可参考工程中的 `App/irq_router.c`。
 *
 * @note 所有接口都应检查 `serial_status_t` 返回值；写入成功表示数据已进入
 *       软件发送队列，不代表数据已经从 UART 引脚发送完成。
 */

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32g4xx_hal.h"

/* -------------------------------------------------------------------------- */
/* 编译期配置                                                                  */
/* -------------------------------------------------------------------------- */

/**
 * @brief 软件 TX 环形缓冲区容量，单位为字节。
 *
 * @details
 * 单次 `serial_stream_try_write()` 的长度不得超过此值。空间不足时，
 * 本次写入整体失败，不会写入部分数据。
 */
#ifndef SERIAL_STREAM_TX_BUFFER_SIZE
#define SERIAL_STREAM_TX_BUFFER_SIZE          512u
#endif

/**
 * @brief 软件 RX 环形缓冲区容量，单位为字节。
 *
 * @details
 * RX DMA 工作缓冲区中的新数据会被复制到此缓冲区。缓冲区空间不足时，
 * 模块保留旧数据，复制仍可容纳的连续前缀，并丢弃剩余的新数据。
 */
#ifndef SERIAL_STREAM_RX_BUFFER_SIZE
#define SERIAL_STREAM_RX_BUFFER_SIZE          1024u
#endif

/**
 * @brief RX Circular DMA 工作缓冲区容量，单位为字节。
 *
 * @details
 * 建议设置为 2 的倍数并保留 HT、TC 和 IDLE 事件。此缓冲区越大，
 * 系统可容忍的最坏中断延迟越长，但每次搬运的数据块也可能更大。
 */
#ifndef SERIAL_STREAM_RX_DMA_BUFFER_SIZE
#define SERIAL_STREAM_RX_DMA_BUFFER_SIZE      128u
#endif

#if (SERIAL_STREAM_TX_BUFFER_SIZE == 0u)
#error "SERIAL_STREAM_TX_BUFFER_SIZE must be greater than zero."
#endif

#if (SERIAL_STREAM_RX_BUFFER_SIZE == 0u)
#error "SERIAL_STREAM_RX_BUFFER_SIZE must be greater than zero."
#endif

#if (SERIAL_STREAM_RX_DMA_BUFFER_SIZE < 2u)
#error "SERIAL_STREAM_RX_DMA_BUFFER_SIZE must be at least 2 bytes."
#endif

#if ((SERIAL_STREAM_RX_DMA_BUFFER_SIZE % 2u) != 0u)
#error "SERIAL_STREAM_RX_DMA_BUFFER_SIZE must be even when DMA HT is used."
#endif

#if (SERIAL_STREAM_RX_DMA_BUFFER_SIZE > UINT16_MAX)
#error "SERIAL_STREAM_RX_DMA_BUFFER_SIZE must fit in the HAL uint16_t length parameter."
#endif

#if (SERIAL_STREAM_TX_BUFFER_SIZE > UINT16_MAX)
#error "SERIAL_STREAM_TX_BUFFER_SIZE must fit in the HAL uint16_t length parameter."
#endif

/* -------------------------------------------------------------------------- */
/* 函数返回状态                                                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief 公共函数的执行结果。
 *
 * @details
 * `status` 只描述本次函数调用是否正常完成，不表示模块的持续运行状态。
 * 模块当前状态应通过 `serial_stream_get_state()`、
 * `serial_stream_get_tx_state()` 和 `serial_stream_get_rx_state()` 查询。
 */
typedef enum
{
    /** 函数正常完成。 */
    SERIAL_STATUS_OK = 0,

    /** 输入指针、长度或输出参数非法。 */
    SERIAL_STATUS_INVALID_ARGUMENT,

    /** 当前模块或通道状态不允许执行该操作。 */
    SERIAL_STATUS_INVALID_STATE,

    /** 模块尚未完成初始化。 */
    SERIAL_STATUS_NOT_INITIALIZED,

    /** 目标缓冲区当前没有足够空间。 */
    SERIAL_STATUS_NO_SPACE,

    /** 当前没有足够数据满足一次完整读取。 */
    SERIAL_STATUS_NO_DATA,

    /** 在当前 RX 数据中没有找到指定分隔符。 */
    SERIAL_STATUS_NOT_FOUND,

    /** 用户提供的输出缓冲区不足以保存目标数据。 */
    SERIAL_STATUS_BUFFER_TOO_SMALL,

    /** 请求长度超过模块能够一次处理的最大长度。 */
    SERIAL_STATUS_TOO_LARGE,

    /** 相关硬件或内部资源当前正忙。 */
    SERIAL_STATUS_BUSY,

    /** 等待类操作超时；当前版本保留此状态供恢复流程或后续扩展使用。 */
    SERIAL_STATUS_TIMEOUT,

    /** 对应 TX 或 RX 通道处于故障状态。 */
    SERIAL_STATUS_FAULT,

    /** STM32 HAL 调用返回错误。 */
    SERIAL_STATUS_HAL_ERROR,

    /** 检测到不应发生的内部状态不一致。 */
    SERIAL_STATUS_INTERNAL_ERROR
} serial_status_t;

/* -------------------------------------------------------------------------- */
/* 状态机                                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief 模块生命周期状态。
 */
typedef enum
{
    /** 尚未调用 `serial_stream_init()`。 */
    SERIAL_STREAM_STATE_UNINITIALIZED = 0,

    /**
     * 已完成软件初始化并绑定 UART 句柄，但尚未调用
     * `serial_stream_start()` 启动 RX DMA。
     */
    SERIAL_STREAM_STATE_INITIALIZED,

    /** 模块已经启动，正常接管 UART 和 DMA。 */
    SERIAL_STREAM_STATE_RUNNING
} serial_stream_state_t;

/**
 * @brief TX 通道状态。
 */
typedef enum
{
    /** TX 通道尚未初始化。 */
    SERIAL_TX_STATE_UNINITIALIZED = 0,

    /** TX 软件队列为空，且没有正在运行的 TX DMA。 */
    SERIAL_TX_STATE_IDLE,

    /**
     * TX 正在工作。
     *
     * 该状态可能表示：
     * - 软件 TX 队列中存在待发送数据；
     * - TX DMA 正在发送；
     * - 存在已预留但尚未完成提交的嵌套写入。
     */
    SERIAL_TX_STATE_ACTIVE,

    /**
     * TX 发生不可自动恢复的错误。
     *
     * 此状态下新的写入请求会被拒绝。调用
     * `serial_stream_recover_tx()` 会中止 TX、丢弃整个 TX 队列并恢复为空闲状态。
     */
    SERIAL_TX_STATE_FAULT
} serial_tx_state_t;

/**
 * @brief RX 通道状态。
 */
typedef enum
{
    /** RX 通道尚未初始化。 */
    SERIAL_RX_STATE_UNINITIALIZED = 0,

    /** RX 已初始化，但 Circular DMA 尚未运行。 */
    SERIAL_RX_STATE_STOPPED,

    /** RX Circular DMA 正常运行。 */
    SERIAL_RX_STATE_ACTIVE,

    /**
     * RX UART 或 DMA 发生硬件错误，接收已停止或不再可信。
     *
     * 软件 RX 环形缓冲区中此前保存的数据仍可读取。上层可自行决定是否先调用
     * `serial_stream_clear_rx()`，随后调用 `serial_stream_recover_rx()`。
     */
    SERIAL_RX_STATE_FAULT
} serial_rx_state_t;

/* -------------------------------------------------------------------------- */
/* 事件                                                                        */
/* -------------------------------------------------------------------------- */

/** @brief 事件位图类型。 */
typedef uint32_t serial_event_mask_t;

/**
 * @brief 瞬时事件位。
 *
 * @details
 * 事件采用“发生过”语义。多个相同事件在读取前会合并为同一位。
 * 调用 `serial_stream_take_events()` 会原子地返回并清除当前事件位。
 *
 * 事件被清除不会改变 TX/RX 状态，也不会清除错误原因或 RX 溢出粘滞标志。
 */
enum
{
    SERIAL_EVENT_NONE        = 0u,

    /**
     * 至少有一个新字节成功从 RX DMA 工作缓冲区搬入软件 RX 环形缓冲区。
     */
    SERIAL_EVENT_RX_DATA     = (1u << 0),

    /**
     * UART 发生 IDLE 事件。
     *
     * 此事件仅表示线路空闲，不自动解释为协议帧结束。
     */
    SERIAL_EVENT_RX_IDLE     = (1u << 1),

    /**
     * 软件 RX 环形缓冲区空间不足，至少有一个新接收字节被丢弃。
     */
    SERIAL_EVENT_RX_OVERFLOW = (1u << 2),

    /**
     * TX 从非空闲状态转换为空闲状态。
     *
     * 触发时软件 TX 队列为空、没有正在复制的写入者，且 TX DMA 已经完成。
     */
    SERIAL_EVENT_TX_IDLE     = (1u << 3),

    /** TX 进入故障状态或记录了新的 TX 错误。 */
    SERIAL_EVENT_TX_ERROR    = (1u << 4),

    /** RX 进入故障状态或记录了新的 RX 错误。 */
    SERIAL_EVENT_RX_ERROR    = (1u << 5)
};

/* -------------------------------------------------------------------------- */
/* 错误码                                                                      */
/* -------------------------------------------------------------------------- */

/** @brief TX 错误位图类型。 */
typedef uint32_t serial_tx_error_mask_t;

/**
 * @brief TX 错误位。
 *
 * @details
 * 调用 `serial_stream_take_tx_errors()` 会返回并清除当前记录的 TX 错误位，
 * 但不会退出 `SERIAL_TX_STATE_FAULT`。只有成功调用
 * `serial_stream_recover_tx()` 才会恢复 TX 通道。
 */
enum
{
    SERIAL_TX_ERROR_NONE       = 0u,

    /** 启动 TX DMA 时 HAL 返回失败。 */
    SERIAL_TX_ERROR_DMA_START  = (1u << 0),

    /** TX DMA 运行过程中报告错误。 */
    SERIAL_TX_ERROR_DMA        = (1u << 1),

    /** UART 报告了影响 TX 的错误。 */
    SERIAL_TX_ERROR_UART       = (1u << 2),

    /** 中止或恢复 TX 硬件失败。 */
    SERIAL_TX_ERROR_RECOVERY   = (1u << 3),

    /** 检测到 TX 内部状态不一致。 */
    SERIAL_TX_ERROR_INTERNAL   = (1u << 4)
};

/** @brief RX 错误位图类型。 */
typedef uint32_t serial_rx_error_mask_t;

/**
 * @brief RX 错误位。
 *
 * @details
 * 调用 `serial_stream_take_rx_errors()` 会返回并清除当前记录的 RX 错误位，
 * 但不会退出 `SERIAL_RX_STATE_FAULT`。只有成功调用
 * `serial_stream_recover_rx()` 才会重新启动 RX Circular DMA。
 *
 * 软件 RX 环形缓冲区溢出不属于硬件故障，不会使 RX 进入 FAULT；
 * 它通过 `SERIAL_EVENT_RX_OVERFLOW` 和独立的溢出查询接口报告。
 */
enum
{
    SERIAL_RX_ERROR_NONE          = 0u,

    /** UART 接收溢出错误 ORE。 */
    SERIAL_RX_ERROR_UART_OVERRUN  = (1u << 0),

    /** UART 帧格式错误 FE。 */
    SERIAL_RX_ERROR_UART_FRAME    = (1u << 1),

    /** UART 噪声错误 NE。 */
    SERIAL_RX_ERROR_UART_NOISE    = (1u << 2),

    /** UART 奇偶校验错误 PE。 */
    SERIAL_RX_ERROR_UART_PARITY   = (1u << 3),

    /** 启动 RX Circular DMA 时 HAL 返回失败。 */
    SERIAL_RX_ERROR_DMA_START     = (1u << 4),

    /** RX DMA 运行过程中报告错误。 */
    SERIAL_RX_ERROR_DMA           = (1u << 5),

    /**
     * RX DMA 工作缓冲区可能在软件处理前发生完整回卷覆盖。
     *
     * 某些极端中断延迟场景下无法精确计算丢失的字节数。
     */
    SERIAL_RX_ERROR_DMA_OVERRUN   = (1u << 6),

    /** 中止或恢复 RX 硬件失败。 */
    SERIAL_RX_ERROR_RECOVERY      = (1u << 7),

    /** 检测到 RX 内部状态不一致。 */
    SERIAL_RX_ERROR_INTERNAL      = (1u << 8)
};

/* -------------------------------------------------------------------------- */
/* 生命周期                                                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief 初始化串行字节流模块的软件状态并绑定 UART 句柄。
 *
 * @param[in] huart
 * 指向已经由 STM32 HAL/CubeMX 初始化完成的 UART 句柄。
 * `huart->hdmatx` 和 `huart->hdmarx` 必须已经配置并绑定。
 *
 * @return
 * - `SERIAL_STATUS_OK`：初始化成功。
 * - `SERIAL_STATUS_INVALID_ARGUMENT`：`huart`、TX DMA 或 RX DMA 句柄为空。
 * - `SERIAL_STATUS_INVALID_STATE`：模块已经运行，不能重复初始化。
 *
 * @details
 * 本函数只初始化软件状态，不启动 RX DMA。完成本函数后，应先完成
 * irq_router 的回调注册，再调用 `serial_stream_start()`。
 *
 * 重复初始化会清空所有软件 TX/RX 数据、事件、错误和统计信息。
 *
 * @note
 * 只能在非中断上下文调用。
 */
serial_status_t serial_stream_init(UART_HandleTypeDef *huart);

/**
 * @brief 启动模块并开始 RX Circular DMA 接收。
 *
 * @return
 * - `SERIAL_STATUS_OK`：启动成功。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：尚未初始化。
 * - `SERIAL_STATUS_INVALID_STATE`：模块已经启动或当前状态不允许启动。
 * - `SERIAL_STATUS_HAL_ERROR`：HAL 启动 RX DMA 失败。
 *
 * @details
 * 成功后模块进入 `SERIAL_STREAM_STATE_RUNNING`，RX 通道进入
 * `SERIAL_RX_STATE_ACTIVE`，TX 通道进入 `SERIAL_TX_STATE_IDLE`。
 *
 * @note
 * 只能在非中断上下文调用。
 */
serial_status_t serial_stream_start(void);

/* -------------------------------------------------------------------------- */
/* TX 写入与查询                                                               */
/* -------------------------------------------------------------------------- */

/**
 * @brief 将一段数据以全有或全无方式写入软件 TX 环形缓冲区。
 *
 * @param[in] data
 * 待发送数据首地址。当 `size` 为 0 时允许为 NULL。
 *
 * @param[in] size
 * 待写入字节数。
 *
 * @return
 * - `SERIAL_STATUS_OK`：全部数据已完整复制到软件 TX 缓冲区。
 * - `SERIAL_STATUS_INVALID_ARGUMENT`：`size > 0` 且 `data == NULL`。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 * - `SERIAL_STATUS_INVALID_STATE`：模块尚未启动。
 * - `SERIAL_STATUS_TOO_LARGE`：`size` 大于 TX 环形缓冲区容量。
 * - `SERIAL_STATUS_NO_SPACE`：当前剩余空间不足，且一个字节也未写入。
 * - `SERIAL_STATUS_FAULT`：TX 通道处于故障状态。
 *
 * @details
 * - 本函数不会阻塞等待空间。
 * - 返回成功只表示数据进入软件缓冲区。
 * - 本函数内部会在必要时调用唯一的 TX 服务逻辑启动 Normal DMA。
 * - 同一次调用写入的数据在 TX 字节流中保持连续，不会被其他生产者插入。
 * - 多个调用之间的顺序按照缓冲区空间预留顺序确定。
 * - 函数返回后，调用者可以立即修改或释放原始数据。
 * - `size == 0` 时直接返回成功，不产生 TX_IDLE 事件。
 *
 * 并发保证：
 * - 可从主循环和普通可屏蔽 ISR 调用。
 * - 支持 STM32G4 单核 Cortex-M4 上的嵌套中断多生产者模型。
 * - 不应从 NMI 或 HardFault 调用。
 * - ISR 中应避免提交过大的数据，以免延长中断执行时间。
 */
serial_status_t serial_stream_try_write(const void *data, size_t size);

/**
 * @brief 查询软件 TX 环形缓冲区当前可预留空间。
 *
 * @return
 * 可用字节数。模块未初始化时返回 0。
 *
 * @details
 * 返回值只是一份瞬时快照。其他中断生产者可能在调用者随后写入前占用空间，
 * 因此不能用本函数替代 `serial_stream_try_write()` 的原子空间检查。
 */
size_t serial_stream_tx_free(void);

/**
 * @brief 查询 TX 是否完全空闲。
 *
 * @return
 * - true：没有正在复制的生产者、软件 TX 队列为空且 TX DMA 未运行。
 * - false：仍有数据待发送、DMA 正在运行、写入正在提交，或模块未就绪。
 */
bool serial_stream_tx_is_idle(void);

/* -------------------------------------------------------------------------- */
/* RX 读取与查询                                                               */
/* -------------------------------------------------------------------------- */

/**
 * @brief 查询软件 RX 环形缓冲区中的可读字节数。
 *
 * @return
 * 当前可读字节数。模块未初始化时返回 0。
 *
 * @note
 * RX 接口只允许一个消费者上下文使用。不要在主循环、不同任务或不同中断中
 * 同时消费同一个 RX 字节流。
 */
size_t serial_stream_rx_available(void);

/**
 * @brief 尽可能多地读取软件 RX 环形缓冲区中的数据。
 *
 * @param[out] destination
 * 输出缓冲区。当 `capacity` 为 0 时允许为 NULL。
 *
 * @param[in] capacity
 * 输出缓冲区容量。
 *
 * @param[out] out_read
 * 返回实际读取并消费的字节数。不得为 NULL。
 *
 * @return
 * - `SERIAL_STATUS_OK`：调用正常完成；没有数据时 `*out_read == 0`。
 * - `SERIAL_STATUS_INVALID_ARGUMENT`：输出参数非法。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 *
 * @details
 * 实际读取量为 `min(serial_stream_rx_available(), capacity)`。
 * 本函数允许在 RX 通道处于 FAULT 时读取故障前已经进入软件缓冲区的数据。
 *
 * @note
 * 只能由单一 RX 消费者调用。
 */
serial_status_t serial_stream_read(
    void *destination,
    size_t capacity,
    size_t *out_read);

/**
 * @brief 以全有或全无方式读取固定数量的 RX 数据。
 *
 * @param[out] destination
 * 输出缓冲区。当 `size` 为 0 时允许为 NULL。
 *
 * @param[in] size
 * 必须一次性读取的字节数。
 *
 * @return
 * - `SERIAL_STATUS_OK`：完整读取并消费了 `size` 字节。
 * - `SERIAL_STATUS_INVALID_ARGUMENT`：参数非法。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 * - `SERIAL_STATUS_TOO_LARGE`：请求长度大于软件 RX 环形缓冲区容量。
 * - `SERIAL_STATUS_NO_DATA`：当前数据不足；不会消费任何字节。
 *
 * @details
 * 适用于长度字段已经确定的协议阶段。对于持续流式协议，也可使用单字节读取
 * 或 `serial_stream_read()` 配合上层状态机。
 *
 * @note
 * 只能由单一 RX 消费者调用。
 */
serial_status_t serial_stream_try_read_exact(void *destination, size_t size);

/**
 * @brief 读取并消费直到指定单字节分隔符为止的数据。
 *
 * @param[in] delimiter
 * 单字节分隔符。
 *
 * @param[out] destination
 * 输出缓冲区。当 `capacity` 为 0 时允许为 NULL。
 *
 * @param[in] capacity
 * 输出缓冲区容量。
 *
 * @param[out] out_size
 * - 成功时：实际复制并消费的字节数。
 * - `SERIAL_STATUS_BUFFER_TOO_SMALL` 时：保存到分隔符为止所需的容量。
 * - `SERIAL_STATUS_NOT_FOUND` 时：写入 0。
 *
 * @return
 * - `SERIAL_STATUS_OK`：找到分隔符，完成复制和消费。
 * - `SERIAL_STATUS_INVALID_ARGUMENT`：参数非法。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 * - `SERIAL_STATUS_NOT_FOUND`：当前 RX 数据中没有分隔符；不消费任何数据。
 * - `SERIAL_STATUS_BUFFER_TOO_SMALL`：找到分隔符但输出空间不足；不消费数据。
 *
 * @details
 * 成功返回的数据包含分隔符本身。例如 RX 数据为 `"ABC\nDEF"`，
 * 使用 `'\n'` 读取后得到 `"ABC\n"`，剩余 `"DEF"`。
 *
 * 本接口仅支持单字节分隔符，适合行文本、AT 命令等简单协议。
 * 对于二进制 payload 可能包含分隔符或使用多字节终止序列的协议，
 * 应由上层协议状态机解析。
 *
 * @note
 * 只能由单一 RX 消费者调用。
 */
serial_status_t serial_stream_try_read_until(
    uint8_t delimiter,
    void *destination,
    size_t capacity,
    size_t *out_size);

/**
 * @brief 尝试读取并消费一个字节。
 *
 * @param[out] byte
 * 接收字节的输出地址，不得为 NULL。
 *
 * @return
 * - `SERIAL_STATUS_OK`：成功读取一个字节。
 * - `SERIAL_STATUS_INVALID_ARGUMENT`：`byte == NULL`。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 * - `SERIAL_STATUS_NO_DATA`：当前没有可读数据。
 *
 * @note
 * 本函数等价于固定长度为 1 的全有或全无读取。
 */
serial_status_t serial_stream_try_read_byte(uint8_t *byte);

/**
 * @brief 清空软件 RX 环形缓冲区中的全部未读数据。
 *
 * @return
 * - `SERIAL_STATUS_OK`：清空成功。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 *
 * @details
 * 本函数不停止 RX DMA，不清除 RX 错误，不清除 RX 溢出统计。
 * 如果 RX 正在正常运行，清空后新数据仍会继续进入软件 RX 缓冲区。
 *
 * 常见恢复顺序：
 *
 * @code
 * protocol_reset();
 * serial_stream_clear_rx();
 * serial_stream_recover_rx();
 * @endcode
 *
 * @note
 * 只能在非中断上下文、且没有其他 RX 消费者同时运行时调用。
 */
serial_status_t serial_stream_clear_rx(void);

/* -------------------------------------------------------------------------- */
/* 事件、状态与错误查询                                                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief 原子地取出并清除当前全部事件位。
 *
 * @return
 * 由 `SERIAL_EVENT_*` 组成的位图。
 *
 * @details
 * 本函数只清除事件位：
 * - 不清除 TX/RX 错误码；
 * - 不退出 TX/RX FAULT 状态；
 * - 不清除 RX 溢出粘滞标志；
 * - 不改变软件缓冲区内容。
 *
 * 可从主循环或普通可屏蔽中断调用。
 */
serial_event_mask_t serial_stream_take_events(void);

/**
 * @brief 查询模块生命周期状态。
 *
 * @return 当前模块生命周期状态。
 */
serial_stream_state_t serial_stream_get_state(void);

/**
 * @brief 查询 TX 通道状态。
 *
 * @return 当前 TX 状态。
 */
serial_tx_state_t serial_stream_get_tx_state(void);

/**
 * @brief 查询 RX 通道状态。
 *
 * @return 当前 RX 状态。
 */
serial_rx_state_t serial_stream_get_rx_state(void);

/**
 * @brief 原子地取出并清除当前记录的 TX 错误位。
 *
 * @return 由 `SERIAL_TX_ERROR_*` 组成的位图。
 *
 * @warning
 * 清除错误位不会使 TX 退出 `SERIAL_TX_STATE_FAULT`，也不会恢复硬件。
 * 必须显式调用 `serial_stream_recover_tx()`。
 */
serial_tx_error_mask_t serial_stream_take_tx_errors(void);

/**
 * @brief 原子地取出并清除当前记录的 RX 错误位。
 *
 * @return 由 `SERIAL_RX_ERROR_*` 组成的位图。
 *
 * @warning
 * 清除错误位不会使 RX 退出 `SERIAL_RX_STATE_FAULT`，也不会重新启动 DMA。
 * 必须显式调用 `serial_stream_recover_rx()`。
 */
serial_rx_error_mask_t serial_stream_take_rx_errors(void);

/* -------------------------------------------------------------------------- */
/* RX 软件缓冲区溢出状态                                                       */
/* -------------------------------------------------------------------------- */

/**
 * @brief 查询软件 RX 环形缓冲区是否曾发生尚未确认的溢出。
 *
 * @return
 * - true：至少有一个新接收字节因空间不足而被丢弃。
 * - false：自初始化或上次清除标志后未发生溢出。
 *
 * @details
 * 这是粘滞标志。读取本函数不会自动清除。
 */
bool serial_stream_rx_overflowed(void);

/**
 * @brief 查询自初始化以来累计丢弃的 RX 字节数。
 *
 * @return 累计丢弃字节数。
 *
 * @note
 * 计数器发生无符号整数回卷时从 0 继续累计。
 */
uint32_t serial_stream_rx_dropped_bytes(void);

/**
 * @brief 查询自初始化以来发生 RX 空间不足的次数。
 *
 * @return
 * 溢出事件累计次数。一次 DMA 数据搬运中即使丢弃多个字节，也只计为一次。
 */
uint32_t serial_stream_rx_overflow_count(void);

/**
 * @brief 清除 RX 溢出粘滞标志。
 *
 * @return
 * - `SERIAL_STATUS_OK`：标志已清除。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 *
 * @details
 * 本函数不会：
 * - 清空软件 RX 缓冲区；
 * - 清除累计丢弃字节数；
 * - 清除累计溢出次数；
 * - 清除已经置位的 `SERIAL_EVENT_RX_OVERFLOW`。
 *
 * 事件位应通过 `serial_stream_take_events()` 单独读取和清除。
 */
serial_status_t serial_stream_clear_rx_overflow(void);

/* -------------------------------------------------------------------------- */
/* 显式错误恢复                                                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief 显式恢复 TX 通道。
 *
 * @return
 * - `SERIAL_STATUS_OK`：恢复成功，TX 进入 IDLE。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 * - `SERIAL_STATUS_INVALID_STATE`：TX 当前不在 FAULT。
 * - `SERIAL_STATUS_HAL_ERROR`：中止或复位 TX 硬件失败，TX 仍保持 FAULT。
 *
 * @details
 * 恢复过程会：
 * - 中止当前 TX UART/DMA 操作；
 * - 丢弃整个软件 TX 队列；
 * - 清除内部 reserve/commit/tail 位置；
 * - 清除嵌套写入深度和 DMA 活动状态；
 * - 将 TX 状态恢复为 IDLE。
 *
 * 恢复不会重发故障前队列中的任何数据。由于模块无法可靠判断 TX 错误发生前
 * 已经从引脚发出了多少字节，自动重发可能导致重复字节，因此明确选择丢弃队列。
 *
 * 已经通过 `serial_stream_take_tx_errors()` 取出的错误码不会恢复。
 *
 * @note
 * 只能在非中断上下文调用。
 */
serial_status_t serial_stream_recover_tx(void);

/**
 * @brief 显式恢复 RX 通道并重新启动 Circular DMA。
 *
 * @return
 * - `SERIAL_STATUS_OK`：恢复成功，RX 进入 ACTIVE。
 * - `SERIAL_STATUS_NOT_INITIALIZED`：模块尚未初始化。
 * - `SERIAL_STATUS_INVALID_STATE`：RX 当前不在 FAULT。
 * - `SERIAL_STATUS_HAL_ERROR`：中止、清错或重新启动 RX DMA 失败。
 *
 * @details
 * 恢复过程会：
 * - 中止旧 RX UART/DMA；
 * - 清除相关 UART/DMA 硬件错误；
 * - 重置 RX DMA 工作缓冲区位置；
 * - 重新启动 Receive-to-IDLE Circular DMA；
 * - 将 RX 状态恢复为 ACTIVE。
 *
 * 本函数不会清空软件 RX 环形缓冲区。上层协议必须自行决定是否在恢复前调用
 * `serial_stream_clear_rx()`，以丢弃故障前已保存但可能不再连续的数据。
 *
 * 已经通过 `serial_stream_take_rx_errors()` 取出的错误码不会恢复。
 *
 * @note
 * 只能在非中断上下文调用。
 */
serial_status_t serial_stream_recover_rx(void);

/* -------------------------------------------------------------------------- */
/* irq_router 转发入口                                                         */
/* -------------------------------------------------------------------------- */

/**
 * @brief 转发 UART TX DMA 发送完成事件。
 *
 * @details
 * irq_router 应在 HAL UART TX 完成回调对应分支中调用本函数。
 * 本函数会推进 TX 环形缓冲区 tail，并通过内部唯一的 TX 服务逻辑继续发送
 * 下一段连续数据；当整个 TX 队列完全清空时产生 `SERIAL_EVENT_TX_IDLE`。
 *
 * @note
 * 预期在中断上下文调用。普通应用代码不应直接调用。
 */
void serial_stream_irq_tx_complete(void);

/**
 * @brief 转发 Receive-to-IDLE RX 事件。
 *
 * @param[in] dma_position
 * HAL 回调提供的 DMA 当前写入位置，取值范围通常为
 * `1 .. SERIAL_STREAM_RX_DMA_BUFFER_SIZE`。
 *
 * @param[in] event_type
 * HAL RX 事件类型，通常为：
 * - `HAL_UART_RXEVENT_HT`
 * - `HAL_UART_RXEVENT_TC`
 * - `HAL_UART_RXEVENT_IDLE`
 *
 * @details
 * 本函数根据上一次 DMA 位置计算新增数据，并将其复制到软件 RX 环形缓冲区。
 * 当空间不足时保留旧数据以及仍能容纳的新数据前缀，丢弃剩余新字节，设置
 * RX_OVERFLOW 事件、粘滞标志和统计计数。
 *
 * 当 `event_type == HAL_UART_RXEVENT_IDLE` 时额外设置
 * `SERIAL_EVENT_RX_IDLE`，但不把 IDLE 解释为协议帧边界。
 *
 * @note
 * 预期在中断上下文调用。普通应用代码不应直接调用。
 */
void serial_stream_irq_rx_event(
    uint16_t dma_position,
    HAL_UART_RxEventTypeTypeDef event_type);

/**
 * @brief 转发 UART 错误事件。
 *
 * @param[in] hal_uart_error_code
 * HAL UART 错误位图，通常来自绑定 UART 句柄的 `ErrorCode` 字段。
 *
 * @details
 * 模块会将 HAL 错误映射到 TX/RX 错误位。影响 RX 连续性的错误会使 RX 进入
 * FAULT；影响 TX 正确性的错误会使 TX 进入 FAULT。模块不会自动恢复。
 *
 * @note
 * 预期在中断上下文调用。普通应用代码不应直接调用。
 */
void serial_stream_irq_uart_error(uint32_t hal_uart_error_code);

/**
 * @brief 转发 TX DMA 错误事件。
 *
 * @param[in] hal_dma_error_code
 * HAL DMA 错误位图，通常来自 TX DMA 句柄的 `ErrorCode` 字段。
 *
 * @details
 * 本函数会记录 TX DMA 错误、设置 TX_ERROR 事件并使 TX 进入 FAULT。
 * 不会自动重试当前 DMA 块。
 *
 * @note
 * 预期在中断上下文调用。普通应用代码不应直接调用。
 */
void serial_stream_irq_tx_dma_error(uint32_t hal_dma_error_code);

/**
 * @brief 转发 RX DMA 错误事件。
 *
 * @param[in] hal_dma_error_code
 * HAL DMA 错误位图，通常来自 RX DMA 句柄的 `ErrorCode` 字段。
 *
 * @details
 * 本函数会记录 RX DMA 错误、设置 RX_ERROR 事件并使 RX 进入 FAULT。
 * 软件 RX 环形缓冲区中已经保存的数据仍然可以读取。
 *
 * @note
 * 预期在中断上下文调用。普通应用代码不应直接调用。
 */
void serial_stream_irq_rx_dma_error(uint32_t hal_dma_error_code);

#ifdef __cplusplus
}
#endif

#endif /* SERIAL_STREAM_H */
