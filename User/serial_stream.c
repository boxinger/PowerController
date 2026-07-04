#include "serial_stream.h"

#include <string.h>

static uint8_t tx_buffer[SERIAL_STREAM_TX_BUFFER_SIZE];
static uint8_t rx_buffer[SERIAL_STREAM_RX_BUFFER_SIZE];
static uint8_t rx_dma_buffer[SERIAL_STREAM_RX_DMA_BUFFER_SIZE];

static UART_HandleTypeDef *serial_uart;

static volatile serial_stream_state_t stream_state = SERIAL_STREAM_STATE_UNINITIALIZED;
static volatile serial_tx_state_t tx_state = SERIAL_TX_STATE_UNINITIALIZED;
static volatile serial_rx_state_t rx_state = SERIAL_RX_STATE_UNINITIALIZED;

static volatile uint32_t tx_tail;
static volatile uint32_t tx_commit_head;
static volatile uint32_t tx_reserve_head;
static volatile uint32_t tx_writer_depth;
static volatile uint32_t tx_dma_active;
static volatile uint32_t tx_dma_length;
static volatile uint32_t tx_idle_reported = 1u;

static volatile uint32_t rx_tail;
static volatile uint32_t rx_head;
static volatile uint32_t rx_dma_position;

static volatile serial_event_mask_t event_flags;
static volatile serial_tx_error_mask_t tx_error_flags;
static volatile serial_rx_error_mask_t rx_error_flags;
static volatile uint32_t rx_overflow_sticky;
static volatile uint32_t rx_dropped_count;
static volatile uint32_t rx_overflow_events;

static uint32_t serial_stream_enter_critical(void);
static void serial_stream_exit_critical(uint32_t primask);
static void serial_stream_copy_to_ring(
    uint8_t *ring,
    size_t ring_size,
    uint32_t position,
    const uint8_t *source,
    size_t size);
static void serial_stream_copy_from_ring(
    uint8_t *destination,
    const uint8_t *ring,
    size_t ring_size,
    uint32_t position,
    size_t size);
static size_t serial_stream_tx_used_unsafe(void);
static size_t serial_stream_rx_used_unsafe(void);
static bool serial_stream_tx_idle_unsafe(void);
static void serial_stream_record_tx_error(serial_tx_error_mask_t error);
static void serial_stream_record_rx_error(serial_rx_error_mask_t error);
static serial_rx_error_mask_t serial_stream_map_uart_rx_error(uint32_t hal_uart_error_code);
static void serial_stream_tx_service(void);
static void serial_stream_check_tx_idle_transition(void);
static void serial_stream_rx_copy_from_dma(uint32_t start, uint32_t end);
static size_t serial_stream_rx_push_segment(const uint8_t *source, size_t size);
static void serial_stream_rx_record_overflow_event(size_t dropped);
static HAL_StatusTypeDef serial_stream_start_rx_dma(void);

static uint32_t serial_stream_enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    return primask;
}

static void serial_stream_exit_critical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void serial_stream_copy_to_ring(
    uint8_t *ring,
    size_t ring_size,
    uint32_t position,
    const uint8_t *source,
    size_t size)
{
    size_t index;
    size_t first;

    if (size == 0u) {
        return;
    }

    index = (size_t)(position % (uint32_t)ring_size);
    first = ring_size - index;
    if (first > size) {
        first = size;
    }

    (void)memcpy(&ring[index], source, first);
    if (first < size) {
        (void)memcpy(&ring[0], &source[first], size - first);
    }
}

static void serial_stream_copy_from_ring(
    uint8_t *destination,
    const uint8_t *ring,
    size_t ring_size,
    uint32_t position,
    size_t size)
{
    size_t index;
    size_t first;

    if (size == 0u) {
        return;
    }

    index = (size_t)(position % (uint32_t)ring_size);
    first = ring_size - index;
    if (first > size) {
        first = size;
    }

    (void)memcpy(destination, &ring[index], first);
    if (first < size) {
        (void)memcpy(&destination[first], &ring[0], size - first);
    }
}

static size_t serial_stream_tx_used_unsafe(void)
{
    return (size_t)(tx_reserve_head - tx_tail);
}

static size_t serial_stream_rx_used_unsafe(void)
{
    return (size_t)(rx_head - rx_tail);
}

static bool serial_stream_tx_idle_unsafe(void)
{
    return (tx_tail == tx_commit_head) &&
           (tx_commit_head == tx_reserve_head) &&
           (tx_writer_depth == 0u) &&
           (tx_dma_active == 0u) &&
           (tx_state == SERIAL_TX_STATE_IDLE);
}

static void serial_stream_record_tx_error(serial_tx_error_mask_t error)
{
    tx_error_flags |= error;
    event_flags |= SERIAL_EVENT_TX_ERROR;
    tx_state = SERIAL_TX_STATE_FAULT;
}

static void serial_stream_record_rx_error(serial_rx_error_mask_t error)
{
    rx_error_flags |= error;
    event_flags |= SERIAL_EVENT_RX_ERROR;
    rx_state = SERIAL_RX_STATE_FAULT;
}

static serial_rx_error_mask_t serial_stream_map_uart_rx_error(uint32_t hal_uart_error_code)
{
    serial_rx_error_mask_t error = SERIAL_RX_ERROR_NONE;

    if ((hal_uart_error_code & HAL_UART_ERROR_ORE) != 0u) {
        error |= SERIAL_RX_ERROR_UART_OVERRUN;
    }
    if ((hal_uart_error_code & HAL_UART_ERROR_FE) != 0u) {
        error |= SERIAL_RX_ERROR_UART_FRAME;
    }
    if ((hal_uart_error_code & HAL_UART_ERROR_NE) != 0u) {
        error |= SERIAL_RX_ERROR_UART_NOISE;
    }
    if ((hal_uart_error_code & HAL_UART_ERROR_PE) != 0u) {
        error |= SERIAL_RX_ERROR_UART_PARITY;
    }

    return error;
}

serial_status_t serial_stream_init(UART_HandleTypeDef *huart)
{
    uint32_t primask;

    if ((huart == NULL) || (huart->hdmatx == NULL) || (huart->hdmarx == NULL)) {
        return SERIAL_STATUS_INVALID_ARGUMENT;
    }

    if ((huart->hdmatx->Init.Mode != DMA_NORMAL) ||
        (huart->hdmarx->Init.Mode != DMA_CIRCULAR)) {
        return SERIAL_STATUS_INVALID_ARGUMENT;
    }

    primask = serial_stream_enter_critical();
    if (stream_state == SERIAL_STREAM_STATE_RUNNING) {
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_INVALID_STATE;
    }

    serial_uart = huart;

    tx_tail = 0u;
    tx_commit_head = 0u;
    tx_reserve_head = 0u;
    tx_writer_depth = 0u;
    tx_dma_active = 0u;
    tx_dma_length = 0u;
    tx_idle_reported = 1u;

    rx_tail = 0u;
    rx_head = 0u;
    rx_dma_position = 0u;

    event_flags = SERIAL_EVENT_NONE;
    tx_error_flags = SERIAL_TX_ERROR_NONE;
    rx_error_flags = SERIAL_RX_ERROR_NONE;
    rx_overflow_sticky = 0u;
    rx_dropped_count = 0u;
    rx_overflow_events = 0u;

    stream_state = SERIAL_STREAM_STATE_INITIALIZED;
    tx_state = SERIAL_TX_STATE_IDLE;
    rx_state = SERIAL_RX_STATE_STOPPED;
    serial_stream_exit_critical(primask);

    return SERIAL_STATUS_OK;
}

static HAL_StatusTypeDef serial_stream_start_rx_dma(void)
{
    return HAL_UARTEx_ReceiveToIdle_DMA(
        serial_uart,
        rx_dma_buffer,
        (uint16_t)SERIAL_STREAM_RX_DMA_BUFFER_SIZE);
}

serial_status_t serial_stream_start(void)
{
    HAL_StatusTypeDef hal_status;
    uint32_t primask;

    if (serial_uart == NULL) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }

    primask = serial_stream_enter_critical();
    if (stream_state == SERIAL_STREAM_STATE_RUNNING) {
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_INVALID_STATE;
    }
    if (stream_state != SERIAL_STREAM_STATE_INITIALIZED) {
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_NOT_INITIALIZED;
    }
    rx_dma_position = 0u;
    serial_stream_exit_critical(primask);

    hal_status = serial_stream_start_rx_dma();
    if (hal_status != HAL_OK) {
        primask = serial_stream_enter_critical();
        serial_stream_record_rx_error(SERIAL_RX_ERROR_DMA_START);
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_HAL_ERROR;
    }

    primask = serial_stream_enter_critical();
    stream_state = SERIAL_STREAM_STATE_RUNNING;
    tx_state = SERIAL_TX_STATE_IDLE;
    rx_state = SERIAL_RX_STATE_ACTIVE;
    serial_stream_exit_critical(primask);

    return SERIAL_STATUS_OK;
}

serial_status_t serial_stream_try_write(const void *data, size_t size)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t start;
    uint32_t primask;
    serial_status_t status = SERIAL_STATUS_OK;

    if ((size > 0u) && (data == NULL)) {
        return SERIAL_STATUS_INVALID_ARGUMENT;
    }
    if (size > SERIAL_STREAM_TX_BUFFER_SIZE) {
        return SERIAL_STATUS_TOO_LARGE;
    }
    if (size == 0u) {
        return SERIAL_STATUS_OK;
    }

    primask = serial_stream_enter_critical();
    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        status = SERIAL_STATUS_NOT_INITIALIZED;
    } else if (stream_state != SERIAL_STREAM_STATE_RUNNING) {
        status = SERIAL_STATUS_INVALID_STATE;
    } else if (tx_state == SERIAL_TX_STATE_FAULT) {
        status = SERIAL_STATUS_FAULT;
    } else if ((SERIAL_STREAM_TX_BUFFER_SIZE - serial_stream_tx_used_unsafe()) < size) {
        status = SERIAL_STATUS_NO_SPACE;
    } else {
        start = tx_reserve_head;
        tx_reserve_head += (uint32_t)size;
        tx_writer_depth++;
        tx_state = SERIAL_TX_STATE_ACTIVE;
        tx_idle_reported = 0u;
    }
    serial_stream_exit_critical(primask);

    if (status != SERIAL_STATUS_OK) {
        return status;
    }

    serial_stream_copy_to_ring(
        tx_buffer,
        SERIAL_STREAM_TX_BUFFER_SIZE,
        start,
        bytes,
        size);
    __DMB();

    primask = serial_stream_enter_critical();
    if (tx_writer_depth == 0u) {
        serial_stream_record_tx_error(SERIAL_TX_ERROR_INTERNAL);
        status = SERIAL_STATUS_INTERNAL_ERROR;
    } else {
        tx_writer_depth--;
        if (tx_writer_depth == 0u) {
            tx_commit_head = tx_reserve_head;
        }
    }
    serial_stream_exit_critical(primask);

    if (status == SERIAL_STATUS_OK) {
        serial_stream_tx_service();
    }

    return status;
}

size_t serial_stream_tx_free(void)
{
    uint32_t primask;
    size_t used;

    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        return 0u;
    }

    primask = serial_stream_enter_critical();
    used = serial_stream_tx_used_unsafe();
    if (used > SERIAL_STREAM_TX_BUFFER_SIZE) {
        used = SERIAL_STREAM_TX_BUFFER_SIZE;
    }
    serial_stream_exit_critical(primask);

    return SERIAL_STREAM_TX_BUFFER_SIZE - used;
}

bool serial_stream_tx_is_idle(void)
{
    uint32_t primask;
    bool idle;

    primask = serial_stream_enter_critical();
    idle = serial_stream_tx_idle_unsafe();
    serial_stream_exit_critical(primask);

    return idle;
}

static void serial_stream_tx_service(void)
{
    uint8_t *dma_data = NULL;
    uint16_t dma_size = 0u;
    HAL_StatusTypeDef hal_status;
    uint32_t primask;
    uint32_t pending;
    uint32_t index;
    uint32_t contiguous;

    primask = serial_stream_enter_critical();
    if ((stream_state != SERIAL_STREAM_STATE_RUNNING) ||
        (tx_state == SERIAL_TX_STATE_FAULT) ||
        (tx_dma_active != 0u)) {
        serial_stream_exit_critical(primask);
        return;
    }

    pending = tx_commit_head - tx_tail;
    if (pending == 0u) {
        if (tx_writer_depth == 0u) {
            tx_state = SERIAL_TX_STATE_IDLE;
        }
        serial_stream_exit_critical(primask);
        return;
    }

    index = tx_tail % (uint32_t)SERIAL_STREAM_TX_BUFFER_SIZE;
    contiguous = (uint32_t)SERIAL_STREAM_TX_BUFFER_SIZE - index;
    if (contiguous > pending) {
        contiguous = pending;
    }

    tx_dma_active = 1u;
    tx_dma_length = contiguous;
    tx_state = SERIAL_TX_STATE_ACTIVE;
    dma_data = &tx_buffer[index];
    dma_size = (uint16_t)contiguous;
    serial_stream_exit_critical(primask);

    hal_status = HAL_UART_Transmit_DMA(serial_uart, dma_data, dma_size);
    if (hal_status != HAL_OK) {
        primask = serial_stream_enter_critical();
        tx_dma_active = 0u;
        tx_dma_length = 0u;
        serial_stream_record_tx_error(SERIAL_TX_ERROR_DMA_START);
        serial_stream_exit_critical(primask);
    }
}

void serial_stream_irq_tx_complete(void)
{
    uint32_t primask;

    primask = serial_stream_enter_critical();
    if ((tx_state == SERIAL_TX_STATE_FAULT) ||
        (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED)) {
        serial_stream_exit_critical(primask);
        return;
    }

    if ((tx_dma_active == 0u) || (tx_dma_length == 0u)) {
        serial_stream_record_tx_error(SERIAL_TX_ERROR_INTERNAL);
        serial_stream_exit_critical(primask);
        return;
    }

    tx_tail += tx_dma_length;
    tx_dma_length = 0u;
    tx_dma_active = 0u;
    if ((tx_tail == tx_commit_head) && (tx_writer_depth == 0u)) {
        tx_state = SERIAL_TX_STATE_IDLE;
    }
    serial_stream_exit_critical(primask);

    serial_stream_tx_service();
    serial_stream_check_tx_idle_transition();
}

static void serial_stream_check_tx_idle_transition(void)
{
    uint32_t primask;

    primask = serial_stream_enter_critical();
    if (serial_stream_tx_idle_unsafe() && (tx_idle_reported == 0u)) {
        tx_idle_reported = 1u;
        event_flags |= SERIAL_EVENT_TX_IDLE;
    }
    serial_stream_exit_critical(primask);
}

size_t serial_stream_rx_available(void)
{
    uint32_t primask;
    size_t used;

    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        return 0u;
    }

    primask = serial_stream_enter_critical();
    used = serial_stream_rx_used_unsafe();
    if (used > SERIAL_STREAM_RX_BUFFER_SIZE) {
        used = SERIAL_STREAM_RX_BUFFER_SIZE;
    }
    serial_stream_exit_critical(primask);

    return used;
}

serial_status_t serial_stream_read(void *destination, size_t capacity, size_t *out_read)
{
    uint8_t *out = (uint8_t *)destination;
    uint32_t primask;
    uint32_t start;
    size_t available;
    size_t to_read;

    if ((out_read == NULL) || ((capacity > 0u) && (destination == NULL))) {
        return SERIAL_STATUS_INVALID_ARGUMENT;
    }
    *out_read = 0u;
    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }

    primask = serial_stream_enter_critical();
    available = serial_stream_rx_used_unsafe();
    if (available > SERIAL_STREAM_RX_BUFFER_SIZE) {
        available = SERIAL_STREAM_RX_BUFFER_SIZE;
    }
    to_read = available;
    if (to_read > capacity) {
        to_read = capacity;
    }
    start = rx_tail;
    serial_stream_exit_critical(primask);

    serial_stream_copy_from_ring(out, rx_buffer, SERIAL_STREAM_RX_BUFFER_SIZE, start, to_read);

    primask = serial_stream_enter_critical();
    rx_tail += (uint32_t)to_read;
    serial_stream_exit_critical(primask);

    *out_read = to_read;

    return SERIAL_STATUS_OK;
}

serial_status_t serial_stream_try_read_exact(void *destination, size_t size)
{
    uint8_t *out = (uint8_t *)destination;
    uint32_t primask;
    uint32_t start;
    size_t available;

    if ((size > 0u) && (destination == NULL)) {
        return SERIAL_STATUS_INVALID_ARGUMENT;
    }
    if (size > SERIAL_STREAM_RX_BUFFER_SIZE) {
        return SERIAL_STATUS_TOO_LARGE;
    }
    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }
    if (size == 0u) {
        return SERIAL_STATUS_OK;
    }

    primask = serial_stream_enter_critical();
    available = serial_stream_rx_used_unsafe();
    if (available < size) {
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_NO_DATA;
    }
    start = rx_tail;
    serial_stream_exit_critical(primask);

    serial_stream_copy_from_ring(out, rx_buffer, SERIAL_STREAM_RX_BUFFER_SIZE, start, size);

    primask = serial_stream_enter_critical();
    rx_tail += (uint32_t)size;
    serial_stream_exit_critical(primask);

    return SERIAL_STATUS_OK;
}

serial_status_t serial_stream_try_read_until(
    uint8_t delimiter,
    void *destination,
    size_t capacity,
    size_t *out_size)
{
    uint8_t *out = (uint8_t *)destination;
    uint32_t primask;
    uint32_t start;
    size_t available;
    size_t offset;
    size_t needed = 0u;
    bool found = false;

    if ((out_size == NULL) || ((capacity > 0u) && (destination == NULL))) {
        return SERIAL_STATUS_INVALID_ARGUMENT;
    }
    *out_size = 0u;
    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }

    primask = serial_stream_enter_critical();
    available = serial_stream_rx_used_unsafe();
    if (available > SERIAL_STREAM_RX_BUFFER_SIZE) {
        available = SERIAL_STREAM_RX_BUFFER_SIZE;
    }
    start = rx_tail;
    serial_stream_exit_critical(primask);

    for (offset = 0u; offset < available; offset++) {
        size_t index = (size_t)((start + (uint32_t)offset) % (uint32_t)SERIAL_STREAM_RX_BUFFER_SIZE);
        if (rx_buffer[index] == delimiter) {
            needed = offset + 1u;
            found = true;
            break;
        }
    }

    if (!found) {
        return SERIAL_STATUS_NOT_FOUND;
    }

    if (capacity < needed) {
        *out_size = needed;
        return SERIAL_STATUS_BUFFER_TOO_SMALL;
    }

    serial_stream_copy_from_ring(out, rx_buffer, SERIAL_STREAM_RX_BUFFER_SIZE, start, needed);

    primask = serial_stream_enter_critical();
    rx_tail += (uint32_t)needed;
    serial_stream_exit_critical(primask);

    *out_size = needed;

    return SERIAL_STATUS_OK;
}

serial_status_t serial_stream_try_read_byte(uint8_t *byte)
{
    if (byte == NULL) {
        return SERIAL_STATUS_INVALID_ARGUMENT;
    }

    return serial_stream_try_read_exact(byte, 1u);
}

serial_status_t serial_stream_clear_rx(void)
{
    uint32_t primask;

    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }

    primask = serial_stream_enter_critical();
    rx_tail = rx_head;
    serial_stream_exit_critical(primask);

    return SERIAL_STATUS_OK;
}

serial_event_mask_t serial_stream_take_events(void)
{
    uint32_t primask;
    serial_event_mask_t events;

    primask = serial_stream_enter_critical();
    events = event_flags;
    event_flags = SERIAL_EVENT_NONE;
    serial_stream_exit_critical(primask);

    return events;
}

serial_stream_state_t serial_stream_get_state(void)
{
    return stream_state;
}

serial_tx_state_t serial_stream_get_tx_state(void)
{
    return tx_state;
}

serial_rx_state_t serial_stream_get_rx_state(void)
{
    return rx_state;
}

serial_tx_error_mask_t serial_stream_take_tx_errors(void)
{
    uint32_t primask;
    serial_tx_error_mask_t errors;

    primask = serial_stream_enter_critical();
    errors = tx_error_flags;
    tx_error_flags = SERIAL_TX_ERROR_NONE;
    serial_stream_exit_critical(primask);

    return errors;
}

serial_rx_error_mask_t serial_stream_take_rx_errors(void)
{
    uint32_t primask;
    serial_rx_error_mask_t errors;

    primask = serial_stream_enter_critical();
    errors = rx_error_flags;
    rx_error_flags = SERIAL_RX_ERROR_NONE;
    serial_stream_exit_critical(primask);

    return errors;
}

bool serial_stream_rx_overflowed(void)
{
    return (rx_overflow_sticky != 0u);
}

uint32_t serial_stream_rx_dropped_bytes(void)
{
    return rx_dropped_count;
}

uint32_t serial_stream_rx_overflow_count(void)
{
    return rx_overflow_events;
}

serial_status_t serial_stream_clear_rx_overflow(void)
{
    uint32_t primask;

    if (stream_state == SERIAL_STREAM_STATE_UNINITIALIZED) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }

    primask = serial_stream_enter_critical();
    rx_overflow_sticky = 0u;
    serial_stream_exit_critical(primask);

    return SERIAL_STATUS_OK;
}

serial_status_t serial_stream_recover_tx(void)
{
    HAL_StatusTypeDef hal_status;
    uint32_t primask;

    if (serial_uart == NULL) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }

    primask = serial_stream_enter_critical();
    if (tx_state != SERIAL_TX_STATE_FAULT) {
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_INVALID_STATE;
    }
    serial_stream_exit_critical(primask);

    hal_status = HAL_UART_AbortTransmit(serial_uart);
    if (hal_status != HAL_OK) {
        primask = serial_stream_enter_critical();
        serial_stream_record_tx_error(SERIAL_TX_ERROR_RECOVERY);
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_HAL_ERROR;
    }

    primask = serial_stream_enter_critical();
    tx_tail = 0u;
    tx_commit_head = 0u;
    tx_reserve_head = 0u;
    tx_writer_depth = 0u;
    tx_dma_active = 0u;
    tx_dma_length = 0u;
    tx_idle_reported = 1u;
    tx_state = SERIAL_TX_STATE_IDLE;
    serial_stream_exit_critical(primask);

    return SERIAL_STATUS_OK;
}

serial_status_t serial_stream_recover_rx(void)
{
    HAL_StatusTypeDef hal_status;
    uint32_t primask;

    if (serial_uart == NULL) {
        return SERIAL_STATUS_NOT_INITIALIZED;
    }

    primask = serial_stream_enter_critical();
    if (rx_state != SERIAL_RX_STATE_FAULT) {
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_INVALID_STATE;
    }
    rx_dma_position = 0u;
    serial_stream_exit_critical(primask);

    hal_status = HAL_UART_AbortReceive(serial_uart);
    if (hal_status != HAL_OK) {
        primask = serial_stream_enter_critical();
        serial_stream_record_rx_error(SERIAL_RX_ERROR_RECOVERY);
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_HAL_ERROR;
    }

    serial_uart->ErrorCode = HAL_UART_ERROR_NONE;

    hal_status = serial_stream_start_rx_dma();
    if (hal_status != HAL_OK) {
        primask = serial_stream_enter_critical();
        serial_stream_record_rx_error(SERIAL_RX_ERROR_DMA_START | SERIAL_RX_ERROR_RECOVERY);
        serial_stream_exit_critical(primask);
        return SERIAL_STATUS_HAL_ERROR;
    }

    primask = serial_stream_enter_critical();
    rx_state = SERIAL_RX_STATE_ACTIVE;
    stream_state = SERIAL_STREAM_STATE_RUNNING;
    serial_stream_exit_critical(primask);

    return SERIAL_STATUS_OK;
}

static size_t serial_stream_rx_push_segment(const uint8_t *source, size_t size)
{
    size_t used;
    size_t free_space;
    size_t to_copy;
    size_t dropped;
    uint32_t primask;

    if (size == 0u) {
        return 0u;
    }

    primask = serial_stream_enter_critical();
    used = serial_stream_rx_used_unsafe();
    if (used > SERIAL_STREAM_RX_BUFFER_SIZE) {
        serial_stream_record_rx_error(SERIAL_RX_ERROR_INTERNAL);
        serial_stream_exit_critical(primask);
        return 0u;
    }

    free_space = SERIAL_STREAM_RX_BUFFER_SIZE - used;
    to_copy = size;
    if (to_copy > free_space) {
        to_copy = free_space;
    }

    serial_stream_copy_to_ring(rx_buffer, SERIAL_STREAM_RX_BUFFER_SIZE, rx_head, source, to_copy);
    rx_head += (uint32_t)to_copy;

    if (to_copy > 0u) {
        event_flags |= SERIAL_EVENT_RX_DATA;
    }

    dropped = size - to_copy;
    serial_stream_exit_critical(primask);

    return dropped;
}

static void serial_stream_rx_record_overflow_event(size_t dropped)
{
    uint32_t primask;

    if (dropped == 0u) {
        return;
    }

    primask = serial_stream_enter_critical();
    rx_overflow_sticky = 1u;
    rx_dropped_count += (uint32_t)dropped;
    rx_overflow_events++;
    event_flags |= SERIAL_EVENT_RX_OVERFLOW;
    serial_stream_exit_critical(primask);
}

static void serial_stream_rx_copy_from_dma(uint32_t start, uint32_t end)
{
    size_t dropped = 0u;

    if (end > start) {
        dropped += serial_stream_rx_push_segment(&rx_dma_buffer[start], (size_t)(end - start));
    } else if (end < start) {
        dropped += serial_stream_rx_push_segment(
            &rx_dma_buffer[start],
            SERIAL_STREAM_RX_DMA_BUFFER_SIZE - (size_t)start);
        dropped += serial_stream_rx_push_segment(&rx_dma_buffer[0], (size_t)end);
    } else {
        /* Repeated DMA position, no new data. */
    }

    serial_stream_rx_record_overflow_event(dropped);
}

void serial_stream_irq_rx_event(
    uint16_t dma_position,
    HAL_UART_RxEventTypeTypeDef event_type)
{
    uint32_t primask;
    uint32_t old_position;
    uint32_t new_position = dma_position;

    primask = serial_stream_enter_critical();
    if ((stream_state != SERIAL_STREAM_STATE_RUNNING) ||
        (rx_state != SERIAL_RX_STATE_ACTIVE)) {
        serial_stream_exit_critical(primask);
        return;
    }

    if (new_position > SERIAL_STREAM_RX_DMA_BUFFER_SIZE) {
        serial_stream_record_rx_error(SERIAL_RX_ERROR_INTERNAL);
        serial_stream_exit_critical(primask);
        return;
    }

    old_position = rx_dma_position;
    rx_dma_position = new_position;
    serial_stream_exit_critical(primask);

    serial_stream_rx_copy_from_dma(old_position, new_position);

    if (event_type == HAL_UART_RXEVENT_IDLE) {
        primask = serial_stream_enter_critical();
        event_flags |= SERIAL_EVENT_RX_IDLE;
        serial_stream_exit_critical(primask);
    }
}

void serial_stream_irq_uart_error(uint32_t hal_uart_error_code)
{
    serial_rx_error_mask_t rx_error;
    uint32_t primask;

    rx_error = serial_stream_map_uart_rx_error(hal_uart_error_code);
    if (rx_error == SERIAL_RX_ERROR_NONE) {
        return;
    }

    primask = serial_stream_enter_critical();
    serial_stream_record_rx_error(rx_error);
    serial_stream_exit_critical(primask);
}

void serial_stream_irq_tx_dma_error(uint32_t hal_dma_error_code)
{
    uint32_t primask;

    if (hal_dma_error_code == HAL_DMA_ERROR_NONE) {
        return;
    }

    primask = serial_stream_enter_critical();
    tx_dma_active = 0u;
    tx_dma_length = 0u;
    serial_stream_record_tx_error(SERIAL_TX_ERROR_DMA);
    serial_stream_exit_critical(primask);
}

void serial_stream_irq_rx_dma_error(uint32_t hal_dma_error_code)
{
    uint32_t primask;

    if (hal_dma_error_code == HAL_DMA_ERROR_NONE) {
        return;
    }

    primask = serial_stream_enter_critical();
    serial_stream_record_rx_error(SERIAL_RX_ERROR_DMA);
    serial_stream_exit_critical(primask);
}
