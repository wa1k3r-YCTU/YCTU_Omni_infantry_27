#include "remote_control.h"
#include "main.h"
#include "bsp_led.h"
#include <string.h>

#define VT03_FRAME_SIZE 21U

RC_ctrl_t rc_ctrl;
volatile uint32_t vt03_valid_frame_count;
volatile uint32_t vt03_crc_error_count;
volatile uint32_t vt03_uart_error_count;
volatile uint32_t vt03_invalid_frame_count;
volatile uint32_t vt03_last_frame_tick;
static uint8_t candidate[VT03_FRAME_SIZE];
static uint8_t candidate_size;
static uint8_t initialized;
static uint8_t frame_seen;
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

/* Called in a critical section or by the CAN1 receive interrupt. */
static void clear_input(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    ++input_generation;
    rc_ctrl.generation = input_generation;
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
            decode_candidate();
            if (correct_crc)
                candidate_size = 0U;
            else
                memmove(candidate, candidate + 1, --candidate_size);
        }
    }
}


static uint8_t can_frame[21];
static uint8_t can_sequence;
static uint8_t can_next_part;
static uint8_t can_last_sequence;
static uint8_t can_completed;
static uint32_t can_start_tick;
static uint32_t can_completed_tick;
volatile uint32_t vt03_can_fragment_error_count;

void remote_control_receive_can(uint16_t id, const uint8_t *data, uint8_t length)
{
    uint8_t part;
    if (id < VT03_CAN_FIRST_ID || id > VT03_CAN_FIRST_ID + 2U || length != 8U)
        return;
    part = (uint8_t)(id - VT03_CAN_FIRST_ID);
    if (part == 0U)
    {
        if (can_completed && data[0] == can_last_sequence &&
            HAL_GetTick() - can_completed_tick < VT03_TIMEOUT_MS)
            return;
        can_sequence = data[0];
        can_next_part = 1U;
        can_start_tick = HAL_GetTick();
        memcpy(can_frame, data + 1, 7U);
        return;
    }
    if (part != can_next_part || data[0] != can_sequence ||
        HAL_GetTick() - can_start_tick >= 20U)
    {
        can_next_part = 0U;
        ++vt03_can_fragment_error_count;
        return;
    }
    memcpy(can_frame + part * 7U, data + 1, 7U);
    ++can_next_part;
    if (part == 2U)
    {
        can_next_part = 0U;
        can_last_sequence = can_sequence;
        can_completed = 1U;
        can_completed_tick = HAL_GetTick();
        candidate_size = 0U;
        remote_control_feed(can_frame, sizeof(can_frame));
    }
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
    __set_PRIMASK(primask);
}

void remote_control_init(void)
{
    clear_input();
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

