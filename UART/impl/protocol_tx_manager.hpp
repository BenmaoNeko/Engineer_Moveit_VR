/**
 * @file protocol_tx_manager.hpp
 * @author Antigravity
 * @brief 协议发送管理器
 * @version 0.0.1
 * @date 2026-01-06
 */

#pragma once

#include "protocol_packet.hpp"
#include "protocol_builder.hpp"
#include "fifo_buffer.hpp"
#include "../interface/uart_device.hpp"
#include <atomic>

namespace HAL::UART::Protocol
{

// 发送FIFO大小
constexpr size_t TX_FIFO_SIZE = 1024;

class ProtocolTxManager
{
public:
    explicit ProtocolTxManager(IUartDevice& device);

    /**
     * @brief 发送数据包
     * @param function_code 功能码
     * @param data 数据指针
     * @param len 数据长度
     * @return true 成功加入发送队列
     */
    bool send_packet(uint8_t function_code, const uint8_t* data, size_t len);

    /**
     * @brief 主循环处理函数 (尝试发送队列中的数据)
     */
    void process();

    /**
     * @brief 发送完成回调 (在UART Tx Complete中断中调用)
     */
    void on_tx_complete();

private:
    /**
     * @brief 尝试启动发送
     */
    void try_start_tx();

    IUartDevice& device_;
    ProtocolBuilder builder_;
    FifoBuffer<uint8_t, TX_FIFO_SIZE> tx_fifo_;
    std::atomic<bool> is_transmitting_;
};

} // namespace HAL::UART::Protocol
