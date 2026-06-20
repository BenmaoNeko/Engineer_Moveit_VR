/**
 * @file protocol_example.cpp
 * @brief UART协议框架使用示例
 */

#include "uart_hal.hpp"
#include "protocol_hal.hpp"
#include "protocol_example.hpp"
#include <new> // For placement new
#include <string>
// 假设我们使用 UART1
// 定义全局或单例的协议管理器指针
// 使用 placement new 避免堆分配

// ================= 配置常量 =================
#define MOTOR_COUNT 7
#define RAW_MAX_VAL 32767.0f
#define MOTOR_MAX_ANGLE 180.0f
#define FUNC_CODE_FEEDBACK 0x02  // 对应 Python 端的接收功能码

// 预计算缩放因子，减少除法运算
static const float ANGLE_TO_RAW_SCALE = RAW_MAX_VAL / MOTOR_MAX_ANGLE;

// ================= 模拟/硬件接口 (请替换为你的真实API) =================
// 假设你有一个函数能获取电机当前的角度（单位：度）

static HAL::UART::Protocol::ProtocolManager* g_protocol_manager = nullptr;
static uint8_t g_protocol_manager_storage[sizeof(HAL::UART::Protocol::ProtocolManager)];


// =========================================================
// STM32 HAL 中断回调函数集成
// =========================================================
extern "C" {
void app_init()
{
    // 1. 获取UART设备实例
    auto& uart1 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart1);
    
    // 2. 初始化UART
    uart1.init();
    uart1.start(); // 开启基本中断

    // 3. 创建协议管理器 (Placement New)
    g_protocol_manager = new (g_protocol_manager_storage) HAL::UART::Protocol::ProtocolManager(uart1);

    // 4. 注册接收回调
    g_protocol_manager->register_callback([](const HAL::UART::Protocol::Packet& packet) {
        // 处理接收到的数据包
        char data[100];

        sprintf(data , "Received Packet ID: %d, Func: %d, Len: %d\n", packet.id, packet.function_code, packet.length);

        
        //g_protocol_manager->send_packet(0x10, (uint8_t*)data, strlen(data));
    });

    // 5. 启动协议栈 (开始接收)
    g_protocol_manager->init();
}

float Get_Motor_Angle_Degrees(uint8_t motor_id)
{
    // [TODO] 这里替换为读取 CAN总线/编码器 的真实代码
    // return h_motors[motor_id].current_angle;
    
    // 示例：返回一个测试正弦波，方便你在ROS里看波形
    static float t = 0;
    t += 0.001f;
    //return 45.0f * sinf(t + motor_id);
    return 0;
}

// ================= 主循环 =================
void app_loop()
{
    static uint32_t last_send_time = 0;
    
    // 1kHz 发送频率 (每1ms发送一次)
    if (HAL_GetTick() - last_send_time >= 1)
    {
        last_send_time = HAL_GetTick();

        // 1. 准备数据缓冲区 (7个电机 * 2字节 = 14字节)
        int8_t tx_payload[MOTOR_COUNT * 2];

        // 2. 填充数据并进行线性映射
        for (int i = 0; i < MOTOR_COUNT; i++)
        {
            // 获取真实角度 (float)
            float angle_deg = Get_Motor_Angle_Degrees(i);

            // 限幅: 防止角度超过范围导致 int16 溢出
            if (angle_deg > MOTOR_MAX_ANGLE) angle_deg = MOTOR_MAX_ANGLE;
            if (angle_deg < -MOTOR_MAX_ANGLE) angle_deg = -MOTOR_MAX_ANGLE;

            // 线性映射: float -> int16
            // 公式: Raw = Angle * (32767 / 180)
            int16_t raw_value = (int16_t)(angle_deg * ANGLE_TO_RAW_SCALE);
            tx_payload[i * 2] = (raw_value & 0xFF);
            tx_payload[i * 2 + 1] = (raw_value >> 8);
        }

        // 3. 发送数据包
        // 功能码: 0x02 (FUNC_CODE_FEEDBACK)
        // 数据: 将 int16 数组强转为 uint8 指针传入，STM32是小端序，符合 Python struct '<h' 要求
        if (g_protocol_manager)
        {
            g_protocol_manager->send_packet(
                FUNC_CODE_FEEDBACK,
                (uint8_t*)tx_payload,
                sizeof(tx_payload) // 7 * 2 = 14 bytes
            );
        }
    }

    // 主循环处理 (解析接收数据，维持发送队列)
    if (g_protocol_manager)
    {
        g_protocol_manager->process();
    }
}

// 接收空闲中断回调 (对应 receive_dma_idle)
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1 && g_protocol_manager)
    {
        g_protocol_manager->on_rx_complete(Size);
    }
}

// 发送完成回调
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1 && g_protocol_manager)
    {
        g_protocol_manager->on_tx_complete();
    }
}

// 错误回调
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1 && g_protocol_manager)
    {
        g_protocol_manager->on_error();
    }
}

}
