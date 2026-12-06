/**
 * @file    time_base.h
 * @brief   全局毫秒时基（C 板版本：直接用 SysTick 的 HAL_GetTick）
 */
#ifndef TIME_BASE_H
#define TIME_BASE_H

#include <stdint.h>

extern volatile uint32_t time_base_tick;

void time_base_init(void);
void time_base_poll(void);          /* 主循环里每轮调用，把 HAL_GetTick 同步进来 */

static inline uint32_t time_base_get(void)
{
    return time_base_tick;
}

#endif /* TIME_BASE_H */
