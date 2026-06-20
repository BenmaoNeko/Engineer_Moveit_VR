#pragma once

#include "interface/uart_device.hpp"
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>

namespace HAL::UART
{

class LinuxUartDevice : public IUartDevice
{
public:
    explicit LinuxUartDevice(const std::string& port_name);
    ~LinuxUartDevice() override;

    // IUartDevice implementation
    void init() override;
    void init(int baud_rate);
    void start() override;
    void stop();
    bool transmit(const Data &data) override;
    bool receive(Data &data) override;
    bool transmit_byte(uint8_t byte) override;
    bool receive_byte(uint8_t &byte) override;
    bool transmit_dma(const Data &data) override;
    bool receive_dma(Data &data) override;
    bool receive_dma_idle(Data &data) override;
    void register_rx_callback(RemoteDataCallback callback) override;
    void trigger_rx_callbacks(const Data &data) override;
    void clear_ore_error(Data &data) override;
    UART_HandleTypeDef *get_handle() const override;

private:
    void rx_loop();

    std::string port_name_;
    int fd_;
    std::atomic<bool> is_running_;
    std::thread rx_thread_;
    std::mutex callback_mutex_;
    std::vector<RemoteDataCallback> rx_callbacks_;
    
    // Mock handle
    UART_HandleTypeDef handle_;

    // DMA simulation
    uint8_t* dma_rx_buffer_ptr_ = nullptr;
    uint16_t dma_rx_buffer_size_ = 0;
};

} // namespace HAL::UART
