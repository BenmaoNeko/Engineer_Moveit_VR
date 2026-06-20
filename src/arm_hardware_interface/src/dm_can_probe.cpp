#include "arm_hardware_interface/dm_can_debug_utils.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cstdlib>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

bool open_can_socket(const char* ifname, int& sock_fd) {
    sock_fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_fd < 0) {
        return false;
    }

    const int flags = ::fcntl(sock_fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)::fcntl(sock_fd, F_SETFL, flags | O_NONBLOCK);
    }

    struct ifreq ifr {};
    std::snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname);
    if (::ioctl(sock_fd, SIOCGIFINDEX, &ifr) < 0) {
        ::close(sock_fd);
        sock_fd = -1;
        return false;
    }

    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(sock_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(sock_fd);
        sock_fd = -1;
        return false;
    }

    return true;
}

bool send_read_register(int sock_fd, uint16_t motor_id, uint8_t reg_addr) {
    struct can_frame frame {};
    frame.can_id = 0x7FF;
    frame.can_dlc = 4;
    frame.data[0] = static_cast<uint8_t>(motor_id & 0xFF);
    frame.data[1] = static_cast<uint8_t>((motor_id >> 8) & 0xFF);
    frame.data[2] = 0x33;
    frame.data[3] = reg_addr;
    return ::write(sock_fd, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
}

bool wait_for_register_response(
    int sock_fd,
    uint32_t master_id,
    uint8_t reg_addr,
    arm_hardware_interface::RegisterResponsePayload& out)
{
    constexpr int kMaxPolls = 200;
    for (int poll_idx = 0; poll_idx < kMaxPolls; ++poll_idx) {
        struct can_frame frame {};
        const ssize_t n = ::recv(sock_fd, &frame, sizeof(frame), 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                ::usleep(5000);
                continue;
            }
            return false;
        }

        if (static_cast<std::size_t>(n) < sizeof(struct can_frame) || frame.can_dlc < 8) {
            continue;
        }
        if (frame.can_id != master_id) {
            continue;
        }

        const auto decoded =
            arm_hardware_interface::decode_register_response_payload(frame.data, frame.can_dlc);
        if (!decoded.has_value() || decoded->reg_addr != reg_addr) {
            continue;
        }

        out = *decoded;
        return true;
    }

    return false;
}

void print_usage(const char* argv0) {
    std::printf("Usage: %s <can_iface> <esc_id> [master_id]\n", argv0);
    std::printf("Example: %s can0 1 1\n", argv0);
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc < 3) {
        print_usage(argv[0]);
        return 1;
    }

    const char* can_iface = argv[1];
    const uint16_t esc_id = static_cast<uint16_t>(std::strtoul(argv[2], nullptr, 0));
    const uint32_t master_id =
        (argc >= 4) ? static_cast<uint32_t>(std::strtoul(argv[3], nullptr, 0)) : esc_id;

    int sock_fd = -1;
    if (!open_can_socket(can_iface, sock_fd)) {
        std::perror("open_can_socket");
        return 1;
    }

    arm_hardware_interface::RegisterResponsePayload timeout_resp {};
    arm_hardware_interface::RegisterResponsePayload ctrl_mode_resp {};

    if (!send_read_register(sock_fd, esc_id, 0x09) ||
        !wait_for_register_response(sock_fd, master_id, 0x09, timeout_resp)) {
        std::fprintf(stderr, "Failed to read TIMEOUT(0x09) from motor %u via %s\n", esc_id, can_iface);
        ::close(sock_fd);
        return 2;
    }

    if (!send_read_register(sock_fd, esc_id, 0x0A) ||
        !wait_for_register_response(sock_fd, master_id, 0x0A, ctrl_mode_resp)) {
        std::fprintf(stderr, "Failed to read CTRL_MODE(0x0A) from motor %u via %s\n", esc_id, can_iface);
        ::close(sock_fd);
        return 3;
    }

    const auto timeout_desc = arm_hardware_interface::describe_timeout_counts(timeout_resp.value);
    std::printf("Motor 0x%X on %s\n", esc_id, can_iface);
    std::printf("  Master ID : 0x%X\n", master_id);
    std::printf("  TIMEOUT   : %u counts = %llu us = %.3f ms = %.6f s\n",
                timeout_desc.counts,
                static_cast<unsigned long long>(timeout_desc.microseconds),
                timeout_desc.milliseconds,
                timeout_desc.seconds);
    std::printf("  CTRL_MODE : %u (%s)\n",
                ctrl_mode_resp.value,
                arm_hardware_interface::ctrl_mode_name_from_value(ctrl_mode_resp.value));

    ::close(sock_fd);
    return 0;
}
