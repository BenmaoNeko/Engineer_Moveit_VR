#pragma once

#include <cstdint>

namespace arm_script::vr_servo
{

enum class ServoStopAction
{
  ContinueTracking,
  PauseAndRebind,
  FaultUntilTriggerRelease,
};

inline ServoStopAction classifyServoStatus(const int8_t status)
{
  switch (status) {
    case 2:   // HALT_FOR_SINGULARITY
    case 4:   // HALT_FOR_COLLISION
    case -1:  // INVALID
      return ServoStopAction::FaultUntilTriggerRelease;
    case 5:   // JOINT_BOUND: keep sending commands so the user can move away from the limit.
      return ServoStopAction::ContinueTracking;
    default:
      return ServoStopAction::ContinueTracking;
  }
}

}  // namespace arm_script::vr_servo
