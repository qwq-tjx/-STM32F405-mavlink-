
#include "Delay.h"

volatile uint32_t current_time_ms = 0;

void Delay_us(uint32_t xus)
{
    SysTick->LOAD = 168 * xus;   
    SysTick->VAL = 0x00;
    SysTick->CTRL = 0x00000005;
    while(!(SysTick->CTRL & 0x00010000));
    SysTick->CTRL = 0x00000004;
}

void Delay_ms(uint32_t xms)
{
    while(xms--)
    {
        Delay_us(1000);
    }
}

void Delay_s(uint32_t xs)
{
    while(xs--)
    {
        Delay_ms(1000);
    }
}

uint32_t delay_ms_count_get(void)
{
    return current_time_ms;
}

uint8_t delay_ms_count_check(uint32_t last_time, uint32_t interval)
{
    return (delay_ms_count_get() - last_time) >= interval;
}

void delay_tick_update(void)
{
    current_time_ms++;
}

void systick_init(void)
{
	  // 中断优先级分组
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    
    // 配置 SysTick 每 1ms 中断一次
    if (SysTick_Config(SystemCoreClock / 1000)) {
        while(1);
    }
    NVIC_SetPriority(SysTick_IRQn, 0);

}
