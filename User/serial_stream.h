#ifndef SERIAL_STREAM_H
#define SERIAL_STREAM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32g4xx_hal.h"

#ifndef SERIAL_STREAM_TX_BUFFER_SIZE
#define SERIAL_STREAM_TX_BUFFER_SIZE          512u
#endif

#ifndef SERIAL_STREAM_RX_BUFFER_SIZE
#define SERIAL_STREAM_RX_BUFFER_SIZE          1024u
#endif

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

typedef enum
{
    SERIAL_STATUS_OK = 0,
    SERIAL_STATUS_INVALID_ARGUMENT,
    SERIAL_STATUS_INVALID_STATE,
    SERIAL_STATUS_NOT_INITIALIZED,
    SERIAL_STATUS_NO_SPACE,
    SERIAL_STATUS_NO_DATA,
    SERIAL_STATUS_NOT_FOUND,
    SERIAL_STATUS_BUFFER_TOO_SMALL,
    SERIAL_STATUS_TOO_LARGE,
    SERIAL_STATUS_BUSY,
    SERIAL_STATUS_TIMEOUT,
    SERIAL_STATUS_FAULT,
    SERIAL_STATUS_HAL_ERROR,
    SERIAL_STATUS_INTERNAL_ERROR
} serial_status_t;

typedef enum
{
    SERIAL_STREAM_STATE_UNINITIALIZED = 0,
    SERIAL_STREAM_STATE_INITIALIZED,
    SERIAL_STREAM_STATE_RUNNING
} serial_stream_state_t;

typedef enum
{
    SERIAL_TX_STATE_UNINITIALIZED = 0,
    SERIAL_TX_STATE_IDLE,
    SERIAL_TX_STATE_ACTIVE,
    SERIAL_TX_STATE_FAULT
} serial_tx_state_t;

typedef enum
{
    SERIAL_RX_STATE_UNINITIALIZED = 0,
    SERIAL_RX_STATE_STOPPED,
    SERIAL_RX_STATE_ACTIVE,
    SERIAL_RX_STATE_FAULT
} serial_rx_state_t;

typedef uint32_t serial_event_mask_t;

enum
{
    SERIAL_EVENT_NONE        = 0u,
    SERIAL_EVENT_RX_DATA     = (1u << 0),
    SERIAL_EVENT_RX_IDLE     = (1u << 1),
    SERIAL_EVENT_RX_OVERFLOW = (1u << 2),
    SERIAL_EVENT_TX_IDLE     = (1u << 3),
    SERIAL_EVENT_TX_ERROR    = (1u << 4),
    SERIAL_EVENT_RX_ERROR    = (1u << 5)
};

typedef uint32_t serial_tx_error_mask_t;

enum
{
    SERIAL_TX_ERROR_NONE       = 0u,
    SERIAL_TX_ERROR_DMA_START  = (1u << 0),
    SERIAL_TX_ERROR_DMA        = (1u << 1),
    SERIAL_TX_ERROR_UART       = (1u << 2),
    SERIAL_TX_ERROR_RECOVERY   = (1u << 3),
    SERIAL_TX_ERROR_INTERNAL   = (1u << 4)
};

typedef uint32_t serial_rx_error_mask_t;

enum
{
    SERIAL_RX_ERROR_NONE          = 0u,
    SERIAL_RX_ERROR_UART_OVERRUN  = (1u << 0),
    SERIAL_RX_ERROR_UART_FRAME    = (1u << 1),
    SERIAL_RX_ERROR_UART_NOISE    = (1u << 2),
    SERIAL_RX_ERROR_UART_PARITY   = (1u << 3),
    SERIAL_RX_ERROR_DMA_START     = (1u << 4),
    SERIAL_RX_ERROR_DMA           = (1u << 5),
    SERIAL_RX_ERROR_DMA_OVERRUN   = (1u << 6),
    SERIAL_RX_ERROR_RECOVERY      = (1u << 7),
    SERIAL_RX_ERROR_INTERNAL      = (1u << 8)
};

serial_status_t serial_stream_init(UART_HandleTypeDef *huart);
serial_status_t serial_stream_start(void);

serial_status_t serial_stream_try_write(const void *data, size_t size);
size_t serial_stream_tx_free(void);
bool serial_stream_tx_is_idle(void);

size_t serial_stream_rx_available(void);
serial_status_t serial_stream_read(void *destination, size_t capacity, size_t *out_read);
serial_status_t serial_stream_try_read_exact(void *destination, size_t size);
serial_status_t serial_stream_try_read_until(
    uint8_t delimiter,
    void *destination,
    size_t capacity,
    size_t *out_size);
serial_status_t serial_stream_try_read_byte(uint8_t *byte);
serial_status_t serial_stream_clear_rx(void);

serial_event_mask_t serial_stream_take_events(void);
serial_stream_state_t serial_stream_get_state(void);
serial_tx_state_t serial_stream_get_tx_state(void);
serial_rx_state_t serial_stream_get_rx_state(void);
serial_tx_error_mask_t serial_stream_take_tx_errors(void);
serial_rx_error_mask_t serial_stream_take_rx_errors(void);

bool serial_stream_rx_overflowed(void);
uint32_t serial_stream_rx_dropped_bytes(void);
uint32_t serial_stream_rx_overflow_count(void);
serial_status_t serial_stream_clear_rx_overflow(void);

serial_status_t serial_stream_recover_tx(void);
serial_status_t serial_stream_recover_rx(void);

void serial_stream_irq_tx_complete(void);
void serial_stream_irq_rx_event(
    uint16_t dma_position,
    HAL_UART_RxEventTypeTypeDef event_type);
void serial_stream_irq_uart_error(uint32_t hal_uart_error_code);
void serial_stream_irq_tx_dma_error(uint32_t hal_dma_error_code);
void serial_stream_irq_rx_dma_error(uint32_t hal_dma_error_code);

#ifdef __cplusplus
}
#endif

#endif /* SERIAL_STREAM_H */
