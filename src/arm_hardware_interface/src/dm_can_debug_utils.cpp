#include "arm_hardware_interface/dm_can_debug_utils.hpp"

namespace arm_hardware_interface {

std::optional<RegisterResponsePayload> decode_register_response_payload(const uint8_t* data, std::size_t len) {
    if (data == nullptr || len < 8 || data[2] != 0x33) {
        return std::nullopt;
    }

    RegisterResponsePayload payload;
    payload.motor_id = static_cast<uint16_t>(data[0]) |
                       (static_cast<uint16_t>(data[1]) << 8);
    payload.reg_addr = data[3];
    payload.value = static_cast<uint32_t>(data[4]) |
                    (static_cast<uint32_t>(data[5]) << 8) |
                    (static_cast<uint32_t>(data[6]) << 16) |
                    (static_cast<uint32_t>(data[7]) << 24);
    return payload;
}

TimeoutDescription describe_timeout_counts(uint32_t counts) {
    TimeoutDescription desc;
    desc.counts = counts;
    desc.microseconds = static_cast<uint64_t>(counts) * 50ULL;
    desc.milliseconds = static_cast<double>(desc.microseconds) / 1000.0;
    desc.seconds = static_cast<double>(desc.microseconds) / 1000000.0;
    return desc;
}

const char* ctrl_mode_name_from_value(uint32_t mode) {
    switch (mode) {
        case 1: return "MIT";
        case 2: return "POS_VEL";
        case 3: return "VEL";
        case 4: return "TORQUE_POS";
        default: return "UNKNOWN";
    }
}

}  // namespace arm_hardware_interface
