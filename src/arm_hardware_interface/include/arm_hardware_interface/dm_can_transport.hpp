#pragma once

#include <cstdint>
#include <string>

namespace arm_hardware_interface {

struct DmCanFeedback {
    uint8_t motor_id = 0;
    uint8_t error = 0;
    float position = 0.0f;
    float velocity = 0.0f;
    float torque = 0.0f;
    uint8_t mos_temperature = 0;
    uint8_t rotor_temperature = 0;
};

class DmCanTransport {
public:
    ~DmCanTransport();

    bool open(const std::string& ifname);
    void close();
    bool is_open() const;
    int socket_fd() const { return socket_fd_; }

    void set_mit_limits(float p_max, float v_max, float t_max);

    bool send_enable(uint32_t can_id);
    bool send_disable(uint32_t can_id);
    bool send_zero(uint32_t can_id);
    bool send_clear_error(uint32_t can_id);
    bool send_mit(uint32_t can_id, float p_des, float v_des, float kp, float kd, float t_ff);
    bool send_mit(uint32_t can_id, float p_des, float v_des, float kp, float kd, float t_ff,
                  float p_max, float v_max, float t_max);

    bool read_feedback(uint32_t expected_master_id, uint32_t expected_motor_id, DmCanFeedback& out);
    bool read_feedback(uint32_t expected_master_id, uint32_t expected_motor_id,
                       float p_max, float v_max, float t_max, DmCanFeedback& out);

    // Public for direct frame parsing in read()
    static float uint_to_float(uint16_t value, float min, float max, int bits);

private:
    static uint16_t float_to_uint(float value, float min, float max, int bits);

    bool send_special(uint32_t can_id, uint8_t cmd_byte);
    bool send_frame(uint32_t frame_id, const uint8_t* data, uint8_t len);

    int socket_fd_ = -1;
    float p_max_ = 3.141593f;
    float v_max_ = 30.0f;
    float t_max_ = 10.0f;
};

}  // namespace arm_hardware_interface
