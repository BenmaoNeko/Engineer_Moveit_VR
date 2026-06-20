#include "arm_hardware_interface/linux_uart_device.hpp"
#include "impl/protocol_tx_manager.hpp"
#include "impl/protocol_rx_manager.hpp"
#include <iostream>
#include <thread>
#include <chrono>
#include <atomic>
#include <csignal>
#include <vector>
#include <mutex>
#include <iomanip>
#include <cmath>

// ================= Protocol Constants =================
constexpr int MOTOR_COUNT = 7;
constexpr float RAW_MAX_VAL = 32767.0f;
constexpr float MOTOR_MAX_ANGLE = 180.0f;
constexpr uint8_t FUNC_CODE_COMMAND = 0x01;
// Pre-calculate scale
constexpr float ANGLE_TO_RAW_SCALE = RAW_MAX_VAL / MOTOR_MAX_ANGLE;
constexpr float RAW_TO_ANGLE_SCALE = MOTOR_MAX_ANGLE / RAW_MAX_VAL;
constexpr double DEG_TO_RAD = M_PI / 180.0;

std::atomic<bool> g_running(true);

void signal_handler(int)
{
    g_running = false;
}

/**
 * @brief Class to handle robot arm serial communication test
 */
class RobotArmSerialTest {
public:
    RobotArmSerialTest(const std::string& port) 
        : device_(port), 
          tx_manager_(device_)
    {
    }

    ~RobotArmSerialTest() {
        stop();
    }

    void init() {
        device_.init();
        // No RX needed for sending test, but good to have to avoid buffer overflow if device sends back
        device_.register_rx_callback([](const HAL::UART::Data&){}); 
    }

    void start() {
        device_.start();
    }

    void stop() {
        // Device destructor handles thread joining
    }

    // Send joint angles (in degrees)
    void send_command(const std::vector<float>& angles) {
        if (angles.size() != MOTOR_COUNT) return;

        int8_t tx_payload[MOTOR_COUNT * 2];

        for (int i = 0; i < MOTOR_COUNT; i++) {
            float angle_deg = angles[i];

            // Limit
            if (angle_deg > MOTOR_MAX_ANGLE) angle_deg = MOTOR_MAX_ANGLE;
            if (angle_deg < -MOTOR_MAX_ANGLE) angle_deg = -MOTOR_MAX_ANGLE;

            int16_t raw_value = static_cast<int16_t>(angle_deg * ANGLE_TO_RAW_SCALE);

            tx_payload[i * 2] = (raw_value & 0xFF);
            tx_payload[i * 2 + 1] = (raw_value >> 8);
        }

        // Send packet
        if (tx_manager_.send_packet(FUNC_CODE_COMMAND, (uint8_t*)tx_payload, sizeof(tx_payload))) {
            tx_manager_.process();
            // CRITICAL FIX: Manually signal completion for synchronous Linux UART
            tx_manager_.on_tx_complete();
        } else {
            std::cerr << "Failed to send packet (Buffer full?)" << std::endl;
        }
    }

    // Precise timing loop
    void run_loop() {
        std::cout << "Driver started. Sending data..." << std::endl;
        
        auto start_time = std::chrono::steady_clock::now();
        auto next_loop_time = start_time;
        
        // Sine wave parameters
        float amplitude = 30.0f; // degrees
        float frequency = 0.5f; // Hz (0.5 cycle per second)
        
        // Loop at 100Hz (10ms)
        const std::chrono::milliseconds loop_interval(10);
        
        long long loop_count = 0;
        auto last_print_time = std::chrono::steady_clock::now();
        float last_angle = 0.0f;

        while (g_running)
        {
            auto now = std::chrono::steady_clock::now();
            double elapsed_seconds = std::chrono::duration<double>(now - start_time).count();

            // Generate sine wave
            float angle = amplitude * std::sin(2.0f * M_PI * frequency * elapsed_seconds);
            
            std::vector<float> cmd_angles(MOTOR_COUNT, angle);
            
            // Send
            send_command(cmd_angles);
            
            // Print status every 10 packets (100ms) to check smoothness
            // We print every 100ms so the user can see if freq is stable
            if (++loop_count % 10 == 0) {
                double dt = std::chrono::duration<double>(now - last_print_time).count();
                double freq = 10.0 / dt; // 10 packets over dt seconds
                float delta_angle = angle - last_angle;
                
                std::cout << "Time: " << std::fixed << std::setprecision(3) << elapsed_seconds 
                          << "s | Angle: " << std::setw(6) << angle 
                          << " | Delta: " << std::setw(6) << delta_angle
                          << " | Freq: " << std::setw(5) << freq << " Hz" << std::endl;
                
                last_print_time = now;
                last_angle = angle;
            }

            // Sleep until next interval
            next_loop_time += loop_interval;
            std::this_thread::sleep_until(next_loop_time);
        }
    }

private:
    HAL::UART::LinuxUartDevice device_;
    HAL::UART::Protocol::ProtocolTxManager tx_manager_;
};

int main(int argc, char** argv)
{
    std::string port = "/dev/ttyUSB0"; // Default
    if (argc > 1)
    {
        port = argv[1];
    }

    std::cout << "Starting Serial Sending Test on " << port << "..." << std::endl;
    std::cout << "Generating Sine Wave Command at 100Hz..." << std::endl;
    std::signal(SIGINT, signal_handler);

    try
    {
        RobotArmSerialTest robot(port);
        robot.init();
        robot.start();

        robot.run_loop();

    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "Exiting..." << std::endl;
    return 0;
}
