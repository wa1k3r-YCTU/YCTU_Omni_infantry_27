#include "remote_control.h"
#include "bsp_led.h"
#include "usart.h"
#include <string.h>

#define VT03_DMA_SIZE 128U
#define VT03_FRAME_SIZE 21U

RC_ctrl_t rc_ctrl;
volatile uint32_t vt03_valid_frame_count;
volatile uint32_t vt03_crc_error_count;
volatile uint32_t vt03_uart_error_count;
volatile uint32_t vt03_invalid_frame_count;
volatile uint32_t vt03_last_frame_tick;
static uint8_t dma_rx[VT03_DMA_SIZE];
static uint16_t dma_position;
static uint8_t candidate[VT03_FRAME_SIZE];
static uint8_t candidate_size;
static uint8_t initialized;
static uint8_t frame_seen;
static uint8_t start_needed;
static uint32_t input_generation;
static uint32_t previous_tick;
static uint8_t previous_mode;

static uint16_t read_bits(const uint8_t *data, uint16_t offset, uint8_t width)
{
    uint16_t value = 0U;
    for (uint8_t i = 0U; i < width; ++i)
    {
        uint16_t bit = offset + i;
        value |= (uint16_t)(((data[bit >> 3] >> (bit & 7U)) & 1U) << i);
    }
    return value;
}

static uint16_t crc16(const uint8_t *data)
{
    uint16_t crc = 0xFFFFU;
    for (uint8_t i = 0U; i < 19U; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit)
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0x8408U) : (uint16_t)(crc >> 1);
    }
    return crc;
}

/* Called with interrupts disabled or from the USART1/DMA RX handler. */
static void clear_input(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    ++input_generation;
    rc_ctrl.generation = input_generation;
}


#define VT03_FORWARD_QUEUE_SIZE 8U
static uint8_t forward_frames[VT03_FORWARD_QUEUE_SIZE][VT03_FRAME_SIZE];
static uint32_t forward_ticks[VT03_FORWARD_QUEUE_SIZE];
static uint8_t forward_head, forward_tail, forward_count;
static uint8_t forward_fault;
volatile uint32_t vt03_forward_overflow_count;
volatile uint32_t vt03_rx_byte_count;

static void queue_candidate(void)
{
    if (forward_count == VT03_FORWARD_QUEUE_SIZE)
    {
        forward_head = forward_tail = forward_count = 0U;
        forward_fault = 1U;
        ++vt03_forward_overflow_count;
        clear_input();
    }
    memcpy(forward_frames[forward_tail], candidate, VT03_FRAME_SIZE);
    forward_ticks[forward_tail] = HAL_GetTick();
    forward_tail = (forward_tail + 1U) % VT03_FORWARD_QUEUE_SIZE;
    ++forward_count;
}

/* Returns a fresh candidate once. Faults are forwarded as a deliberately bad CRC. */
uint8_t remote_control_take_forward_frame(uint8_t *frame, uint32_t *received_tick)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t available = 0U;
    __disable_irq();
    if (forward_count && HAL_GetTick() - forward_ticks[forward_head] >= 30U)
    {
        forward_head = forward_tail = forward_count = 0U;
        forward_fault = 1U;
        clear_input();
    }
    if (forward_fault)
    {
        uint16_t crc;
        memset(frame, 0, VT03_FRAME_SIZE);
        frame[0] = 0xA9U;
        frame[1] = 0x53U;
        crc = crc16(frame) ^ 0xFFFFU;
        frame[19] = (uint8_t)crc;
        frame[20] = (uint8_t)(crc >> 8);
        *received_tick = HAL_GetTick();
        forward_fault = 0U;
        available = 1U;
    }
    else if (forward_count)
    {
        memcpy(frame, forward_frames[forward_head], VT03_FRAME_SIZE);
        *received_tick = forward_ticks[forward_head];
        forward_head = (forward_head + 1U) % VT03_FORWARD_QUEUE_SIZE;
        --forward_count;
        available = 1U;
    }
    __set_PRIMASK(primask);
    return available;
}
static void decode_candidate(void)
{
    RC_ctrl_t next = {0};
    if (frame_seen && HAL_GetTick() - vt03_last_frame_tick >= VT03_TIMEOUT_MS)
        clear_input();
    uint16_t raw[4];
    uint16_t received = (uint16_t)candidate[19] | ((uint16_t)candidate[20] << 8);
    if (received != crc16(candidate))
    {
        ++vt03_crc_error_count;
        clear_input();
        return;
    }
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        raw[i] = read_bits(candidate, 16U + 11U * i, 11U);
        if (raw[i] < RC_CH_VALUE_MIN || raw[i] > RC_CH_VALUE_MAX)
        {
            ++vt03_invalid_frame_count;
            clear_input();
            return;
        }
    }
    next.mode = (uint8_t)read_bits(candidate, 60U, 2U);
    next.pause = (uint8_t)read_bits(candidate, 62U, 1U);
    next.custom_left = (uint8_t)read_bits(candidate, 63U, 1U);
    next.custom_right = (uint8_t)read_bits(candidate, 64U, 1U);
    next.trigger = (uint8_t)read_bits(candidate, 76U, 1U);
    if (next.mode > VT03_MODE_S)
    {
        ++vt03_invalid_frame_count;
        clear_input();
        return;
    }
    next.rc.ch[0] = (int16_t)raw[2] - 1024; /* forward */
    next.rc.ch[1] = (int16_t)raw[3] - 1024; /* lateral */
    next.rc.ch[2] = (int16_t)raw[0] - 1024; /* right horizontal */
    next.rc.ch[3] = (int16_t)raw[1] - 1024; /* right vertical */
    next.rc.ch[4] = (int16_t)read_bits(candidate, 65U, 11U) - 1024;
    next.mouse.x = (int16_t)read_bits(candidate, 80U, 16U);
    next.mouse.y = (int16_t)read_bits(candidate, 96U, 16U);
    next.mouse.press_l = (read_bits(candidate, 128U, 2U) != 0U);
    next.mouse.press_r = (read_bits(candidate, 130U, 2U) != 0U);
    next.key.v = read_bits(candidate, 136U, 16U);
    next.frame_id = ++vt03_valid_frame_count;
    next.frame_dt_ms = HAL_GetTick() - previous_tick;
    previous_tick = HAL_GetTick();
    if (next.frame_dt_ms > VT03_TIMEOUT_MS) next.frame_dt_ms = 0U;
    if (next.pause || next.mode == VT03_MODE_C)
    {
        clear_input();
    }
    if (previous_mode != next.mode) ++input_generation;
    previous_mode = next.mode;
    next.generation = input_generation;
    /* Fresh valid N/S input acts directly, including after RX/power recovery. */
    next.active = !next.pause && next.mode != VT03_MODE_C;
    if (next.active && next.mode == VT03_MODE_S)
    {
        next.mouse_total_x = rc_ctrl.mouse_total_x + (uint32_t)(int32_t)next.mouse.x;
        next.mouse_total_y = rc_ctrl.mouse_total_y + (uint32_t)(int32_t)next.mouse.y;
    }
    rc_ctrl = next;
    vt03_last_frame_tick = HAL_GetTick();
    frame_seen = 1U;
    receive_led_mark();
}

void remote_control_feed(const uint8_t *data, uint16_t length)
{
    for (uint16_t i = 0U; i < length; ++i)
    {
        candidate[candidate_size++] = data[i];
        while (candidate_size && candidate[0] != 0xA9U)
        {
            memmove(candidate, candidate + 1, --candidate_size);
        }
        if (candidate_size >= 2U && candidate[1] != 0x53U)
        {
            memmove(candidate, candidate + 1, --candidate_size);
            continue;
        }
        if (candidate_size == VT03_FRAME_SIZE)
        {
            uint16_t received = (uint16_t)candidate[19] | ((uint16_t)candidate[20] << 8);
            uint8_t correct_crc = (received == crc16(candidate));
            queue_candidate();
            decode_candidate();
            if (correct_crc)
                candidate_size = 0U;
            else
                memmove(candidate, candidate + 1, --candidate_size);
        }
    }
}

void remote_control_rx_event(uint16_t size)
{
    if (size == 0U || size > VT03_DMA_SIZE) return;
    vt03_rx_byte_count += size >= dma_position ? (uint32_t)(size - dma_position) :
                          VT03_DMA_SIZE - dma_position + size;
    if (size > dma_position)
        remote_control_feed(dma_rx + dma_position, size - dma_position);
    else if (size < dma_position)
    {
        remote_control_feed(dma_rx + dma_position, VT03_DMA_SIZE - dma_position);
        remote_control_feed(dma_rx, size);
    }
    dma_position = size;
}

void remote_control_uart_error(void)
{
    ++vt03_uart_error_count;
    forward_fault = 1U;
    forward_head = forward_tail = forward_count = 0U;
    clear_input();
    start_needed = 1U;
}

void remote_control_service(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (frame_seen && HAL_GetTick() - vt03_last_frame_tick >= VT03_TIMEOUT_MS)
    {
        clear_input();
        frame_seen = 0U;
        candidate_size = 0U;
    }
    if (start_needed && huart1.RxState == HAL_UART_STATE_READY)
    {
        dma_position = 0U;
        candidate_size = 0U;
        start_needed = (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_rx, sizeof(dma_rx)) != HAL_OK);
    }
    __set_PRIMASK(primask);
}

void remote_control_init(void)
{
    clear_input();
    start_needed = 1U;
    initialized = 1U;
    remote_control_service();
}

uint8_t remote_control_active(void)
{
    return initialized && frame_seen && rc_ctrl.active &&
           HAL_GetTick() - vt03_last_frame_tick < VT03_TIMEOUT_MS;
}

uint8_t remote_control_read(RC_ctrl_t *output)
{
    uint32_t primask;
    remote_control_service();
    primask = __get_PRIMASK();
    __disable_irq();
    *output = rc_ctrl;
    if (!remote_control_active())
    {
        memset(output, 0, sizeof(*output));
        output->generation = input_generation;
    }
    __set_PRIMASK(primask);
    return output->active;
}

const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1) remote_control_uart_error();
}
