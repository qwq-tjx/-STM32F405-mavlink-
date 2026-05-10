#include "mavlink.h"
#include "Serial.h"
#include "uart2.h"
#include "Delay.h"
#include "DSHOT.h"

// ========== 油门命令环形缓冲区 ==========
#define THROTTLE_CMD_QUEUE_SIZE  32

typedef struct {
    uint8_t channel;
    uint16_t value;
} throttle_cmd_t;

static throttle_cmd_t cmd_queue[THROTTLE_CMD_QUEUE_SIZE];
static volatile uint16_t cmd_head = 0;
static volatile uint16_t cmd_tail = 0;

 uint8_t throttle_cmd_enqueue(uint8_t channel, uint16_t value)
{
    // 1. 计算下一个写位置
    uint16_t next_head = (cmd_head + 1) % THROTTLE_CMD_QUEUE_SIZE;
    
    // 2. 检查队列是否已满
    if (next_head == cmd_tail) {
        return 0;  // 队列满，入队失败
    }
    
    // 3. 写入数据
    cmd_queue[cmd_head].channel = channel;
    cmd_queue[cmd_head].value = value;
    
    // 4. 移动写指针
    cmd_head = next_head;
    return 1;  // 入队成功
}

 uint8_t throttle_cmd_dequeue(uint8_t *channel, uint16_t *value)
{
    // 1. 检查队列是否为空
    if (cmd_head == cmd_tail) {
        return 0;  // 队列空，出队失败
    }
    
    // 2. 读取数据
    *channel = cmd_queue[cmd_tail].channel;
    *value = cmd_queue[cmd_tail].value;
    
    // 3. 移动读指针
    cmd_tail = (cmd_tail + 1) % THROTTLE_CMD_QUEUE_SIZE;
    return 1;  // 出队成功
}

uint8_t throttle_cmd_available(void)
{
    return (cmd_head - cmd_tail + THROTTLE_CMD_QUEUE_SIZE) % THROTTLE_CMD_QUEUE_SIZE;
}

// MAVLink 系统ID配置（非常重要！）
mavlink_system_t mavlink_system = {
    .sysid = 1,    // 系统ID（飞控默认1）
    .compid = 1    // 组件ID
};

// 底层串口发送字节（MAVLink 库回调用）
void mavlink_send_uart_bytes(mavlink_channel_t chan, const uint8_t *ch, int length)
{
    (void)chan;
    for (int i = 0; i < length; i++) {
        uart2_send_byte(ch[i]);
    }
}

// 发送 MAVLink 消息（通用）
void mavlink_send_message(const mavlink_message_t *msg)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buffer, msg);
    
    // 直接调用底层发送，不用重复写循环
    mavlink_send_uart_bytes(MAVLINK_COMM_0, buffer, len);
}

// 发送心跳包（最终版）
void mavlink_send_heartbeat(void)
{
    mavlink_message_t msg;

    // 带通道的打包函数 → 更稳定、兼容所有MAVLink库
    mavlink_msg_heartbeat_pack_chan(
        mavlink_system.sysid,
        mavlink_system.compid,
        MAVLINK_COMM_0,  // 通道（必须加）
        &msg,
        MAV_TYPE_GENERIC,        // 设备类型：通用
        MAV_AUTOPILOT_GENERIC,    // 飞控类型：通用
        0,                       // base_mode
        0,                       // custom_mode
        MAV_STATE_ACTIVE          // 系统状态：工作中
    );

    mavlink_send_message(&msg);
}

// ========== 处理接收到的MAVLink消息 ==========
static void process_mavlink_message(mavlink_message_t *msg)
{
    switch (msg->msgid) {
        
        case MAVLINK_MSG_ID_HEARTBEAT:  // ID = 0
        {
            // 处理心跳包
            break;
        }
        
        case MAVLINK_MSG_ID_REQUEST_DATA_STREAM:  // ID = 66
        {
            // 静默忽略
            break;
        }
        
        case MAVLINK_MSG_ID_COMMAND_LONG:  // ID = 76
        {
            mavlink_command_long_t cmd;
            mavlink_msg_command_long_decode(msg, &cmd);
            
            if (cmd.target_system == mavlink_system.sysid || cmd.target_system == 0) {
                
       switch (cmd.command) {
                    
		case 183:  // MAV_CMD_DO_SET_SERVO (油门控制)
		{
			uint8_t servo_channel = (uint8_t)cmd.param1;
			uint16_t servo_value = (uint16_t)cmd.param2;
			
			// 单个通道更新（9-12 对应电机 1-4）
			if (servo_channel >= 9 && servo_channel <= 12) {
				uint8_t motor_idx = servo_channel - 9;
				if (servo_value > 4095) servo_value = 4095;
				current_throttle[motor_idx] = servo_value;
				
				// 快速更新单个通道
				DShot_UpdateSingleChannel(motor_idx, servo_value);
				DShot_RestartDMAChannel(motor_idx);
				
				Serial_Printf("[THROTTLE] Motor %d set to %d\r\n", motor_idx + 1, servo_value);
			}
			// 可选：批量更新（同步按钮使用通道 0xFF）
			else if (servo_channel == 0xFF) {
				current_throttle[0] = servo_value;
				current_throttle[1] = servo_value;
				current_throttle[2] = servo_value;
				current_throttle[3] = servo_value;
				DShot_UpdateAllChannels();
				Serial_Printf("[THROTTLE] All motors sync to %d\r\n", servo_value);
			}
			break;
		}
										
                    case 512:  // MAV_CMD_REQUEST_MESSAGE (请求消息)
                    case 511:  // MAV_CMD_SET_MESSAGE_INTERVAL (设置消息间隔)
                    {
                        // 忽略，不打印
                        break;
                    }
                    
                    case 520:  // MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES (请求飞控能力)
                    {
                        uint8_t custom_version[8] = {0};
                        uint8_t uid2[18] = {0};
                        mavlink_msg_autopilot_version_send(
                            MAVLINK_COMM_0,
                            0, 0, 0, 0, 0,
                            custom_version, custom_version, custom_version,
                            0, 0, 0, uid2);
                        break;
                    }
                    
                    default:
                        break;
                }
            }
            break;
        }
        
        default:
            break;
    }
}

// ========== 逐字节解析MAVLink数据 ==========
void mavlink_parse_byte(uint8_t data)
{
    static mavlink_message_t msg;
    static mavlink_status_t status;
    
    if (mavlink_parse_char(MAVLINK_COMM_0, data, &msg, &status)) {
        process_mavlink_message(&msg);
    }
}

uint8_t mavlink_get_system_id(void)
{
    return mavlink_system.sysid;
}

uint8_t mavlink_get_component_id(void)
{
    return mavlink_system.compid;
}
