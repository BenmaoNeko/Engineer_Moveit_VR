#include "arm_hardware_interface/dm_can_debug_utils.hpp"

#include <cassert>
#include <cstdint>

int main() {
    {
        const uint8_t data[8] = {0x01, 0x00, 0x33, 0x09, 0x20, 0xA1, 0x07, 0x00};
        const auto resp = arm_hardware_interface::decode_register_response_payload(data, 8);
        assert(resp.has_value());
        assert(resp->motor_id == 0x0001);
        assert(resp->reg_addr == 0x09);
        assert(resp->value == 500000u);
    }

    {
        const auto timeout = arm_hardware_interface::describe_timeout_counts(500000u);
        assert(timeout.counts == 500000u);
        assert(timeout.microseconds == 25000000u);
        assert(timeout.milliseconds == 25000.0);
    }

    return 0;
}
