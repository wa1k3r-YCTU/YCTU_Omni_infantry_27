#include "bsp_led.h"
#include "main.h"

extern TIM_HandleTypeDef htim5;

void aRGB_led_show(uint32_t aRGB)
{
    static uint8_t alpha;
    static uint16_t red,green,blue;

    alpha = (aRGB & 0xFF000000) >> 24;
    red = ((aRGB & 0x00FF0000) >> 16) * alpha;
    green = ((aRGB & 0x0000FF00) >> 8) * alpha;
    blue = ((aRGB & 0x000000FF) >> 0) * alpha;

    __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1, blue);
    __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_2, green);
    __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_3, red);
}



/* Mark verified input in the RX handler; render from a task. */
static volatile uint32_t receive_tick;
static volatile uint8_t receive_seen;
static uint32_t blink_tick;
static uint8_t blink_on;
static uint8_t link_was_fresh;

void receive_led_mark(void)
{
    receive_tick = HAL_GetTick();
    receive_seen = 1U;
}

void receive_led_update(uint32_t color)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t last_tick;
    uint8_t seen;
    uint32_t now;
    uint8_t fresh;

    __disable_irq();
    last_tick = receive_tick;
    seen = receive_seen;
    __set_PRIMASK(primask);
    now = HAL_GetTick();
    fresh = seen && (now - last_tick < 100U);

    if (!fresh)
    {
        blink_on = 0U;
    }
    else if (!link_was_fresh)
    {
        blink_on = 1U;
        blink_tick = now;
    }
    else if (now - blink_tick >= 150U)
    {
        blink_on = !blink_on;
        blink_tick = now;
    }
    link_was_fresh = fresh;
    aRGB_led_show(blink_on ? color : 0U);
}
