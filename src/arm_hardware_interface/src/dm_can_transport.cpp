#include "arm_hardware_interface/dm_can_transport.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace arm_hardware_interface {

namespace {

constexpr float kKpMax = 500.0f;
constexpr float kKdMax = 5.0f;

}  // namespace

DmCanTransport::~DmCanTransport() {
    close();
}

bool DmCanTransport::open(const std::string& ifname) {
    close();

    socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (socket_fd_ < 0) {
        return false;
    }

    const int recv_own_msgs = 0;
    (void)::setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &recv_own_msgs, sizeof(recv_own_msgs));

    const int flags = ::fcntl(socket_fd_, F_GETFL, 0);
    if (flags >= 0) {
        (void)::fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK);
    }

    struct ifreq ifr {};
    std::snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname.c_str());
    if (::ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
        close();
        return false;
    }

    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(socket_fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        close();
        return false;
    }

    return true;
}

void DmCanTransport::close() {
    if (socket_fd_ >= 0) {
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
}

bool DmCanTransport::is_open() const {
    return socket_fd_ >= 0;
}

void DmCanTransport::set_mit_limits(float p_max, float v_max, float t_max) {
    p_max_ = p_max;
    v_max_ = v_max;
    t_max_ = t_max;
}

bool DmCanTransport::send_enable(uint32_t can_id) {
    return send_special(can_id, 0xFC);
}

bool DmCanTransport::send_disable(uint32_t can_id) {
    return send_special(can_id, 0xFD);
}

bool DmCanTransport::send_zero(uint32_t can_id) {
    return send_special(can_id, 0xFE);
}

bool DmCanTransport::send_clear_error(uint32_t can_id) {
    return send_special(can_id, 0xFB);
}

bool DmCanTransport::send_mit(uint32_t can_id, float p_des, float v_des, float kp, float kd, float t_ff) {
    return send_mit(can_id, p_des, v_des, kp, kd, t_ff, p_max_, v_max_, t_max_);
}

bool DmCanTransport::send_mit(uint32_t can_id, float p_des, float v_des, float kp, float kd, float t_ff,
                              float p_max, float v_max, float t_max) {
    const uint16_t p_int = float_to_uint(p_des, -p_max, p_max, 16);
    const uint16_t v_int = float_to_uint(v_des, -v_max, v_max, 12);
    const uint16_t kp_int = float_to_uint(kp, 0.0f, kKpMax, 12);
    const uint16_t kd_int = float_to_uint(kd, 0.0f, kKdMax, 12);
    const uint16_t t_int = float_to_uint(t_ff, -t_max, t_max, 12);

    uint8_t data[8];
    data[0] = static_cast<uint8_t>((p_int >> 8) & 0xFF);
    data[1] = static_cast<uint8_t>(p_int & 0xFF);
    data[2] = static_cast<uint8_t>((v_int >> 4) & 0xFF);
    data[3] = static_cast<uint8_t>(((v_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F));
    data[4] = static_cast<uint8_t>(kp_int & 0xFF);
    data[5] = static_cast<uint8_t>((kd_int >> 4) & 0xFF);
    data[6] = static_cast<uint8_t>(((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F));
    data[7] = static_cast<uint8_t>(t_int & 0xFF);

    return send_frame(can_id, data, 8);
}

bool DmCanTransport::read_feedback(uint32_t expected_master_id, uint32_t expected_motor_id, DmCanFeedback& out) {
    return read_feedback(expected_master_id, expected_motor_id, p_max_, v_max_, t_max_, out);
}

bool DmCanTransport::read_feedback(uint32_t expected_master_id, uint32_t expected_motor_id,
                                   float p_max, float v_max, float t_max, DmCanFeedback& out) {
    if (!is_open()) {
        return false;
    }

    struct can_frame frame {};
    while (true) {
        const ssize_t received = ::recv(socket_fd_, &frame, sizeof(frame), 0);
        if (received < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return false;
            }
            return false;
        }

        if (static_cast<size_t>(received) < sizeof(struct can_frame)) {
            continue;
        }
        if (frame.can_id != expected_master_id || frame.can_dlc < 8) {
            continue;
        }
        if ((frame.data[0] & 0x0F) != (expected_motor_id & 0x0F)) {
            continue;
        }

        const uint16_t pos_int = static_cast<uint16_t>((frame.data[1] << 8) | frame.data[2]);
        const uint16_t vel_int = static_cast<uint16_t>((frame.data[3] << 4) | ((frame.data[4] >> 4) & 0x0F));
        const uint16_t torque_int = static_cast<uint16_t>(((frame.data[4] & 0x0F) << 8) | frame.data[5]);

        out.motor_id = frame.data[0] & 0x0F;
        out.error = static_cast<uint8_t>((frame.data[0] >> 4) & 0x0F);
        out.position = uint_to_float(pos_int, -p_max, p_max, 16);
        out.velocity = uint_to_float(vel_int, -v_max, v_max, 12);
        out.torque = uint_to_float(torque_int, -t_max, t_max, 12);
        out.mos_temperature = frame.data[6];
        out.rotor_temperature = frame.data[7];
        return true;
    }
}

uint16_t DmCanTransport::float_to_uint(float value, float min, float max, int bits) {
    const float clamped = std::clamp(value, min, max);
    const float span = max - min;
    return static_cast<uint16_t>((clamped - min) * ((1 << bits) - 1) / span);
}

float DmCanTransport::uint_to_float(uint16_t value, float min, float max, int bits) {
    const float span = max - min;
    return static_cast<float>(value) * span / static_cast<float>((1 << bits) - 1) + min;
}

bool DmCanTransport::send_special(uint32_t can_id, uint8_t cmd_byte) {
    const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd_byte};
    return send_frame(can_id, data, 8);
}

bool DmCanTransport::send_frame(uint32_t frame_id, const uint8_t* data, uint8_t len) {
    if (!is_open() || len > 8) {
        return false;
    }

    struct can_frame frame {};
    frame.can_id = frame_id;
    frame.can_dlc = len;
    std::memcpy(frame.data, data, len);

    return ::write(socket_fd_, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
}

}  // namespace arm_hardware_interface
