#include "stm32f4xx.h"
#include "Delay.h"
#include "Serial.h"
#include "mavlink.h"
#include "DSHOT.h"
#include "debug_output.h"


int main(void)
{
	systick_init();
    // 初始化调试串口 (UART1)
    USART1_Init();
	Debug_Init();
	uint16_t last_debug_value[4] = {0, 0, 0, 0};
    Serial_Printf("\r\n===== MAVLink & DSHOT Controller Started =====\r\n");
    
    // 初始化 UART2 (MAVLink 通信)
    USART2_Init();
    Serial_Printf("UART2 initialized for MAVLink at 115200\r\n");
    
    // 初始化 DSHOT 电机控制
    DShot_Init();
    Serial_Printf("DSHOT initialized, motors idle (0 throttle)\r\n");

	uint32_t last_heartbeat_time = 0;
    uint32_t last_throttle_print_time = 0;
    
    while (1)
    {
        uint32_t current_time = delay_ms_count_get();
        
        // 心跳包：每秒1次
        if (current_time - last_heartbeat_time >= 1000) {
            mavlink_send_heartbeat();
            last_heartbeat_time = current_time;
            //Serial_Printf("Heartbeat sent at time:%d\r\n", last_heartbeat_time);
        }
        
        // 每 500ms 发送一次油门值到串口助手
        if (current_time - last_throttle_print_time >= 500) {
            SendThrottleValues();  // 发送四个通道的油门值
            last_throttle_print_time = current_time;
        }
        
        // ========== 处理油门命令队列 ==========
        uint8_t channel;
        uint16_t value;
        uint8_t any_update = 0;
        
        while (throttle_cmd_available()) {
            throttle_cmd_dequeue(&channel, &value);
            
            // 只在值变化时才打印
            if (last_debug_value[channel] != value) {
                Debug_Printf("[RX] CH%d=%d @%lu\r\n", 
                            channel, value, delay_ms_count_get());
                last_debug_value[channel] = value;
            }
            
            current_throttle[channel] = value;
            any_update = 1;
        }
        
        if (any_update) {
            DShot_UpdateAllChannels();  // 一次性更新所有 DMA
        }
        
        DShot_HandleDMAFlags();
        Debug_Process();
    }
		
}
