#include "DSHOT.h"
#include "TIM.h"

// ==================== 静态变量 ====================
// 当前四个通道的油门值 (0-4095)

volatile uint16_t current_throttle[4] = {0, 0, 0, 0};

// DMA缓冲区（仅本文件内部使用）
static uint32_t dshot_dma_buffer_ch1[ESC_CMD_BUFFER_LEN];
static uint32_t dshot_dma_buffer_ch2[ESC_CMD_BUFFER_LEN];
static uint32_t dshot_dma_buffer_ch3[ESC_CMD_BUFFER_LEN];
static uint32_t dshot_dma_buffer_ch4[ESC_CMD_BUFFER_LEN];

// ==================== 内部函数 ====================

// 4位CRC: 4位分组求和后 mod 16
static uint8_t Custom_CRC4(uint16_t data_12bit)
{
    uint8_t group1 = (data_12bit >> 8) & 0x0F;   // bits 11-8
    uint8_t group2 = (data_12bit >> 4) & 0x0F;   // bits 7-4
    uint8_t group3 = data_12bit & 0x0F;          // bits 3-0
    
    uint8_t sum = group1 + group2 + group3;
    return sum & 0x0F;  // 4位CRC (0-15)
}

// 构建16位帧: 12位油门 + 4位CRC
static uint16_t DShot_BuildFrame(uint16_t throttle)
{
    if(throttle > 4095) throttle = 4095;
    return (throttle << 4) | Custom_CRC4(throttle);
}

// 填充DMA缓冲区（为不同通道添加微小延迟，减少同时翻转）
static void DShot_FillDMABuffer(uint32_t *buf, uint16_t frame, uint8_t channel)
{
    uint8_t i;
    uint32_t base_delay = channel * 10;  // 通道间延迟10个计数周期
    
    for(i = 0; i < 16; i++)
    {
        if(frame & (1 << (15 - i)))
            buf[i] = DSHOT_BIT1 + base_delay;
        else
            buf[i] = DSHOT_BIT0 + base_delay;
    }
    buf[16] = 0;  // 2位纯低电平
    buf[17] = 0;
}

// ==================== 外部接口函数 ====================

// 初始化DSHOT模块 (TIM8和DMA配置)
void DShot_Init(void)
{
    // 初始化TIM8 PWM (ARR=559, PSC=1)
    TIM8_PWM_Init(560-1, 1);
    
    // 初始化DMA缓冲区（全部为0油门）
    DShot_FillDMABuffer(dshot_dma_buffer_ch1, DShot_BuildFrame(0), 0);
    DShot_FillDMABuffer(dshot_dma_buffer_ch2, DShot_BuildFrame(0), 1);
    DShot_FillDMABuffer(dshot_dma_buffer_ch3, DShot_BuildFrame(0), 2);
    DShot_FillDMABuffer(dshot_dma_buffer_ch4, DShot_BuildFrame(0), 3);
    
    // 配置DMA (DMA2_Stream2-7, 通道7)
    MYDMA_Config(DMA2_Stream2, DMA_Channel_7, (uint32_t)&(TIM8->CCR1), 
                 (uint32_t)dshot_dma_buffer_ch1, ESC_CMD_BUFFER_LEN);
    TIM_DMACmd(TIM8, TIM_DMA_CC1, ENABLE);
    
    MYDMA_Config(DMA2_Stream3, DMA_Channel_7, (uint32_t)&(TIM8->CCR2), 
                 (uint32_t)dshot_dma_buffer_ch2, ESC_CMD_BUFFER_LEN);
    TIM_DMACmd(TIM8, TIM_DMA_CC2, ENABLE);
    
    MYDMA_Config(DMA2_Stream4, DMA_Channel_7, (uint32_t)&(TIM8->CCR3), 
                 (uint32_t)dshot_dma_buffer_ch3, ESC_CMD_BUFFER_LEN);
    TIM_DMACmd(TIM8, TIM_DMA_CC3, ENABLE);
    
    MYDMA_Config(DMA2_Stream7, DMA_Channel_7, (uint32_t)&(TIM8->CCR4), 
                 (uint32_t)dshot_dma_buffer_ch4, ESC_CMD_BUFFER_LEN);
    TIM_DMACmd(TIM8, TIM_DMA_CC4, ENABLE);
    
    // 启动所有DMA
    DMA_Cmd(DMA2_Stream2, ENABLE);
    DMA_Cmd(DMA2_Stream3, ENABLE);
    DMA_Cmd(DMA2_Stream4, ENABLE);
    DMA_Cmd(DMA2_Stream7, ENABLE);
}

// 设置单个通道的油门值
void DShot_SetThrottle(uint8_t channel, uint16_t throttle)
{
    if(channel >= 4) return;
    if(throttle > 4095) throttle = 4095;
    current_throttle[channel] = throttle;
}

// 设置所有四个通道的油门值
void DShot_SetAllThrottles(uint16_t t1, uint16_t t2, uint16_t t3, uint16_t t4)
{
    if(t1 > 4095) t1 = 4095;
    if(t2 > 4095) t2 = 4095;
    if(t3 > 4095) t3 = 4095;
    if(t4 > 4095) t4 = 4095;
    
    current_throttle[0] = t1;
    current_throttle[1] = t2;
    current_throttle[2] = t3;
    current_throttle[3] = t4;
    
    DShot_Update();  // 批量更新所有通道
}

// 获取当前油门值
uint16_t DShot_GetThrottle(uint8_t channel)
{
    if(channel >= 4) return 0;
    return current_throttle[channel];
}

// 同步更新所有DMA缓冲区
void DShot_Update(void)
{
    // 等待当前DMA传输完成
    while(DMA_GetFlagStatus(DMA2_Stream2, DMA_FLAG_TCIF2) == RESET);
    while(DMA_GetFlagStatus(DMA2_Stream3, DMA_FLAG_TCIF3) == RESET);
    while(DMA_GetFlagStatus(DMA2_Stream4, DMA_FLAG_TCIF4) == RESET);
    while(DMA_GetFlagStatus(DMA2_Stream7, DMA_FLAG_TCIF7) == RESET);
    
    // 填充新数据
    DShot_FillDMABuffer(dshot_dma_buffer_ch1, DShot_BuildFrame(current_throttle[0]), 0);
    DShot_FillDMABuffer(dshot_dma_buffer_ch2, DShot_BuildFrame(current_throttle[1]), 1);
    DShot_FillDMABuffer(dshot_dma_buffer_ch3, DShot_BuildFrame(current_throttle[2]), 2);
    DShot_FillDMABuffer(dshot_dma_buffer_ch4, DShot_BuildFrame(current_throttle[3]), 3);
    
    // 重新启动DMA
    DMA_Cmd(DMA2_Stream2, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream2, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream2, ENABLE);
    
    DMA_Cmd(DMA2_Stream3, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream3, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream3, ENABLE);
    
    DMA_Cmd(DMA2_Stream4, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream4, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream4, ENABLE);
    
    DMA_Cmd(DMA2_Stream7, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream7, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream7, ENABLE);
}

// DMA传输完成后的重启动函数（需要在main.c的主循环中调用）
void DShot_HandleDMAFlags(void)
{
    if(DMA_GetFlagStatus(DMA2_Stream2, DMA_FLAG_TCIF2) != RESET)
    {
        DMA_ClearFlag(DMA2_Stream2, DMA_FLAG_TCIF2);
        DMA_SetCurrDataCounter(DMA2_Stream2, ESC_CMD_BUFFER_LEN);
        DMA_Cmd(DMA2_Stream2, ENABLE);
    }
    if(DMA_GetFlagStatus(DMA2_Stream3, DMA_FLAG_TCIF3) != RESET)
    {
        DMA_ClearFlag(DMA2_Stream3, DMA_FLAG_TCIF3);
        DMA_SetCurrDataCounter(DMA2_Stream3, ESC_CMD_BUFFER_LEN);
        DMA_Cmd(DMA2_Stream3, ENABLE);
    }
    if(DMA_GetFlagStatus(DMA2_Stream4, DMA_FLAG_TCIF4) != RESET)
    {
        DMA_ClearFlag(DMA2_Stream4, DMA_FLAG_TCIF4);
        DMA_SetCurrDataCounter(DMA2_Stream4, ESC_CMD_BUFFER_LEN);
        DMA_Cmd(DMA2_Stream4, ENABLE);
    }
    if(DMA_GetFlagStatus(DMA2_Stream7, DMA_FLAG_TCIF7) != RESET)
    {
        DMA_ClearFlag(DMA2_Stream7, DMA_FLAG_TCIF7);
        DMA_SetCurrDataCounter(DMA2_Stream7, ESC_CMD_BUFFER_LEN);
        DMA_Cmd(DMA2_Stream7, ENABLE);
    }
}

// 快速更新所有通道（批量同步）
void DShot_UpdateAllChannels(void)
{
    // 填充所有通道的新数据
    DShot_FillDMABuffer(dshot_dma_buffer_ch1, DShot_BuildFrame(current_throttle[0]), 0);
    DShot_FillDMABuffer(dshot_dma_buffer_ch2, DShot_BuildFrame(current_throttle[1]), 1);
    DShot_FillDMABuffer(dshot_dma_buffer_ch3, DShot_BuildFrame(current_throttle[2]), 2);
    DShot_FillDMABuffer(dshot_dma_buffer_ch4, DShot_BuildFrame(current_throttle[3]), 3);
    
    // 重启所有 DMA 流
    DMA_Cmd(DMA2_Stream2, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream2, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream2, ENABLE);
    
    DMA_Cmd(DMA2_Stream3, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream3, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream3, ENABLE);
    
    DMA_Cmd(DMA2_Stream4, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream4, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream4, ENABLE);
    
    DMA_Cmd(DMA2_Stream7, DISABLE);
    DMA_SetCurrDataCounter(DMA2_Stream7, ESC_CMD_BUFFER_LEN);
    DMA_Cmd(DMA2_Stream7, ENABLE);
}

// 快速更新单个通道
void DShot_UpdateSingleChannel(uint8_t channel, uint16_t throttle)
{
    uint16_t frame;
    uint32_t *buf;
    uint32_t base_delay = channel * 10;
    
    if (channel >= 4) return;
    if (throttle > 4095) throttle = 4095;
    
    frame = DShot_BuildFrame(throttle);
    
    switch(channel) {
        case 0: buf = dshot_dma_buffer_ch1; break;
        case 1: buf = dshot_dma_buffer_ch2; break;
        case 2: buf = dshot_dma_buffer_ch3; break;
        case 3: buf = dshot_dma_buffer_ch4; break;
        default: return;
    }
    
    for(int i = 0; i < 16; i++) {
        if(frame & (1 << (15 - i))) {
            buf[i] = DSHOT_BIT1 + base_delay;
        } else {
            buf[i] = DSHOT_BIT0 + base_delay;
        }
    }
    buf[16] = 0;
    buf[17] = 0;
}
// 重启指定通道的 DMA
void DShot_RestartDMAChannel(uint8_t channel)
{
    switch(channel) {
        case 0:
            DMA_Cmd(DMA2_Stream2, DISABLE);
            DMA_SetCurrDataCounter(DMA2_Stream2, ESC_CMD_BUFFER_LEN);
            DMA_Cmd(DMA2_Stream2, ENABLE);
            break;
        case 1:
            DMA_Cmd(DMA2_Stream3, DISABLE);
            DMA_SetCurrDataCounter(DMA2_Stream3, ESC_CMD_BUFFER_LEN);
            DMA_Cmd(DMA2_Stream3, ENABLE);
            break;
        case 2:
            DMA_Cmd(DMA2_Stream4, DISABLE);
            DMA_SetCurrDataCounter(DMA2_Stream4, ESC_CMD_BUFFER_LEN);
            DMA_Cmd(DMA2_Stream4, ENABLE);
            break;
        case 3:
            DMA_Cmd(DMA2_Stream7, DISABLE);
            DMA_SetCurrDataCounter(DMA2_Stream7, ESC_CMD_BUFFER_LEN);
            DMA_Cmd(DMA2_Stream7, ENABLE);
            break;
    }
}

