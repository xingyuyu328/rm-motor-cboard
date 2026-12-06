/**
 * @file    time_base.c
 * @brief   C 板版本：不占用 TIM4，直接复用 SysTick 的 HAL_GetTick()
 */
#include "time_base.h"
#include "main.h"

volatile uint32_t time_base_tick = 0;

void time_base_init(void)
{
    time_base_tick = HAL_GetTick();
}

void time_base_poll(void)
{
    time_base_tick = HAL_GetTick();
}
