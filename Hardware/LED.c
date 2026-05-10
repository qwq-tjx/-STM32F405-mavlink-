#include "stm32f4xx.h"
void LED_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

}


void LED_on(void)
{
		GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

void LED_off(void)
{
		GPIO_ResetBits(GPIOC, GPIO_Pin_13);
}
