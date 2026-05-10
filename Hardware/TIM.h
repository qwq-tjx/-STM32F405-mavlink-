#ifndef __TIM_H
#define __TIM_H
void MYDMA_Config(DMA_Stream_TypeDef *DMA_Streamx,u32 chx,u32 par,u32 mar,u16 ndtr);

void TIM8_PWM_Init(u32 arr,u32 psc);
#endif
