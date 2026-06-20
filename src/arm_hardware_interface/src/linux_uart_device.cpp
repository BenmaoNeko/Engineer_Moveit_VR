#include "arm_hardware_interface/linux_uart_device.hpp"
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <iostream>
#include <system_error>
#include <thread>
#include <chrono>

namespace HAL::UART
{

LinuxUartDevice::LinuxUartDevice(const std::string& port_name)
    : port_name_(port_name), fd_(-1), is_running_(false), dma_rx_buffer_ptr_(nullptr), dma_rx_buffer_size_(0)
{
    // Initialize mock handle
    handle_.Instance = nullptr;
}

LinuxUartDevice::~LinuxUartDevice()
{
    stop();
}

void LinuxUartDevice::init()
{
    init(921600); // Default baud rate
}

void LinuxUartDevice::init(int baud_rate)
{
    // Open without O_SYNC to allow non-blocking/buffered writes for performance
    fd_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0)
    {
        throw std::system_error(errno, std::system_category(), "Failed to open serial port: " + port_name_);
    }

    struct termios options;
    if (tcgetattr(fd_, &options) != 0) {
        throw std::system_error(errno, std::system_category(), "Failed to get serial port attributes");
    }

    // Set baud rate
    speed_t speed;
    switch (baud_rate) {
        case 9600: speed = B9600; break;
        case 19200: speed = B19200; break;
        case 38400: speed = B38400; break;
        case 57600: speed = B57600; break;
        case 115200: speed = B115200; break;
        case 230400: speed = B230400; break;
        case 460800: speed = B460800; break;
        case 921600: speed = B921600; break;
        default: speed = B921600; break;
    }
    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);

    // 8N1
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag &= ~CRTSCTS; // Disable hardware flow control
    options.c_cflag |= CS8;

    // Raw mode
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_oflag &= ~OPOST;

    // Timeout settings: return immediately if data available, wait 0.1s otherwise
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 1;

    if (tcsetattr(fd_, TCSANOW, &options) != 0) {
        throw std::system_error(errno, std::system_category(), "Failed to set serial port attributes");
    }
}

void LinuxUartDevice::stop()
{
    is_running_ = false;
    if (rx_thread_.joinable())
    {
        rx_thread_.join();
    }
    if (fd_ >= 0)
    {
        close(fd_);
        fd_ = -1;
    }
}

void LinuxUartDevice::start()
{
    if (is_running_) return;
    is_running_ = true;
    rx_thread_ = std::thread(&LinuxUartDevice::rx_loop, this);
}

bool LinuxUartDevice::transmit(const Data &data)
{
    if (fd_ < 0) return false;
    
    size_t total_written = 0;
    const uint8_t* ptr = data.buffer;
    size_t remaining = data.size;

    while (remaining > 0)
    {
        ssize_t written = write(fd_, ptr, remaining);
        
        if (written < 0)
        {
            if (errno == EINTR) {
                continue;
            }
            // Other errors
            return false;
        }
        
        total_written += written;
        ptr += written;
        remaining -= written;
    }
    
    return true;
}

bool LinuxUartDevice::receive(Data &data)
{
    // Not implemented for blocking receive in this context
    return false;
}

bool LinuxUartDevice::transmit_byte(uint8_t byte)
{
    Data d;
    d.buffer = &byte;
    d.size = 1;
    return transmit(d);
}

bool LinuxUartDevice::receive_byte(uint8_t &byte)
{
    if (fd_ < 0) return false;
    return read(fd_, &byte, 1) == 1;
}

bool LinuxUartDevice::transmit_dma(const Data &data)
{
    // On Linux, we just use blocking write (or non-blocking if configured)
    // For this simple implementation, we treat it as immediate write
    return transmit(data);
}

bool LinuxUartDevice::receive_dma(Data &data)
{
    // Not implemented
    return false;
}

bool LinuxUartDevice::receive_dma_idle(Data &data)
{
    dma_rx_buffer_ptr_ = data.buffer;
    dma_rx_buffer_size_ = data.size;
    return true;
}

void LinuxUartDevice::register_rx_callback(RemoteDataCallback callback)
{
    std::lock_guard<std::mutex> lock(callback_mutex_);
    rx_callbacks_.push_back(callback);
}

void LinuxUartDevice::trigger_rx_callbacks(const Data &data)
{
    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (auto& cb : rx_callbacks_)
    {
        cb(data);
    }
}

void LinuxUartDevice::clear_ore_error(Data &data)
{
    // No-op on Linux
    (void)data;
}

UART_HandleTypeDef *LinuxUartDevice::get_handle() const
{
    // Return a pointer to the mock handle, but cast to mutable as per interface
    return const_cast<UART_HandleTypeDef*>(&handle_);
}

void LinuxUartDevice::rx_loop()
{
    while (is_running_)
    {
        if (fd_ < 0) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        uint8_t temp_buf[256];
        ssize_t n = read(fd_, temp_buf, sizeof(temp_buf));
        
        if (n > 0)
        {
            // If we have a DMA buffer set, copy data there
            if (dma_rx_buffer_ptr_ != nullptr)
            {
                size_t copy_len = std::min((size_t)n, (size_t)dma_rx_buffer_size_);
                std::memcpy(dma_rx_buffer_ptr_, temp_buf, copy_len);
                
                // Create Data struct pointing to the DMA buffer with received length
                Data d;
                d.buffer = dma_rx_buffer_ptr_; // The buffer now contains the data
                d.size = (uint16_t)copy_len;
                
                trigger_rx_callbacks(d);
            }
            else
            {
                // Just trigger callback with temp buffer
                Data d;
                d.buffer = temp_buf;
                d.size = (uint16_t)n;
                trigger_rx_callbacks(d);
            }
        }
        else
        {
             // Sleep a bit to avoid CPU spin if no data
             std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

} // namespace HAL::UART
