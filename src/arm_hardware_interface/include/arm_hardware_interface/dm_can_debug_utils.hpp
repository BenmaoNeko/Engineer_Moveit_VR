#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

namespace arm_hardware_interface {

struct RegisterResponsePayload {
    uint16_t motor_id = 0;
    uint8_t reg_addr = 0;
    uint32_t value = 0;
};

struct TimeoutDescription {
    uint32_t counts = 0;
    uint64_t microseconds = 0;
    double milliseconds = 0.0;
    double seconds = 0.0;
};

std::optional<RegisterResponsePayload> decode_register_response_payload(const uint8_t* data, std::size_t len);

TimeoutDescription describe_timeout_counts(uint32_t counts);

const char* ctrl_mode_name_from_value(uint32_t mode);

}  // namespace arm_hardware_interface
