#include "rcia_engineer_chassis/chassis_control.hpp"

#include <algorithm>
#include <cmath>

namespace rcia_engineer_chassis
{
namespace
{

constexpr double kSqrt2Over2 = 0.7071067811865476;
constexpr double kTwoPi = 6.283185307179586;
constexpr canid_t kDjiCommandId = 0x200;
constexpr canid_t kDjiFeedbackBaseId = 0x201;
constexpr canid_t kDjiFeedbackLastId = 0x204;

double axisAt(const JoyState & joy, int index)
{
  if (index < 0 || static_cast<size_t>(index) >= joy.axes.size()) {
    return 0.0;
  }
  return joy.axes[static_cast<size_t>(index)];
}

bool buttonPressed(const JoyState & joy, int index)
{
  return index >= 0 && static_cast<size_t>(index) < joy.buttons.size() &&
         joy.buttons[static_cast<size_t>(index)] != 0;
}

uint16_t readBeU16(const can_frame & frame, size_t offset)
{
  return static_cast<uint16_t>((static_cast<uint16_t>(frame.data[offset]) << 8U) |
                               static_cast<uint16_t>(frame.data[offset + 1U]));
}

}  // namespace

double clampValue(double value, double min_value, double max_value)
{
  return std::max(min_value, std::min(max_value, value));
}

double applyDeadband(double value, double deadband)
{
  return std::abs(value) < std::abs(deadband) ? 0.0 : value;
}

std::array<double, 4> computeMecanumTargets(
  double vx_mps, double vy_mps, double wz_radps, const MecanumGeometry & geometry)
{
  const double radius = geometry.wheel_radius_m > 0.0 ? geometry.wheel_radius_m : 0.075;
  const double rotate = wz_radps * geometry.center_to_wheel_m;

  const std::array<double, 4> wheel_rad_s{
    (-kSqrt2Over2 * vx_mps + kSqrt2Over2 * vy_mps + rotate) / radius,
    (kSqrt2Over2 * vx_mps + kSqrt2Over2 * vy_mps + rotate) / radius,
    (kSqrt2Over2 * vx_mps - kSqrt2Over2 * vy_mps + rotate) / radius,
    (-kSqrt2Over2 * vx_mps - kSqrt2Over2 * vy_mps + rotate) / radius,
  };

  std::array<double, 4> wheel_rpm{};
  for (size_t i = 0; i < wheel_rpm.size(); ++i) {
    wheel_rpm[i] = wheel_rad_s[i] * 60.0 / kTwoPi;
  }
  return wheel_rpm;
}

std::array<double, 4> clampWheelTargets(
  const std::array<double, 4> & wheel_rpm, double max_abs_rpm)
{
  std::array<double, 4> result{};
  const double limit = std::abs(max_abs_rpm);
  for (size_t i = 0; i < wheel_rpm.size(); ++i) {
    result[i] = clampValue(wheel_rpm[i], -limit, limit);
  }
  return result;
}

can_frame packDjiCurrentFrame(const std::array<int16_t, 4> & currents)
{
  can_frame frame{};
  frame.can_id = kDjiCommandId;
  frame.can_dlc = 8;
  for (size_t i = 0; i < currents.size(); ++i) {
    const uint16_t raw = static_cast<uint16_t>(currents[i]);
    frame.data[i * 2U] = static_cast<uint8_t>((raw >> 8U) & 0xffU);
    frame.data[i * 2U + 1U] = static_cast<uint8_t>(raw & 0xffU);
  }
  return frame;
}

std::optional<DjiFeedback> parseDjiFeedback(const can_frame & frame)
{
  if ((frame.can_id & CAN_EFF_FLAG) != 0U || frame.can_dlc < 7U) {
    return std::nullopt;
  }

  const canid_t id = frame.can_id & CAN_SFF_MASK;
  if (id < kDjiFeedbackBaseId || id > kDjiFeedbackLastId) {
    return std::nullopt;
  }

  DjiFeedback feedback{};
  feedback.motor_index = static_cast<int>(id - kDjiFeedbackBaseId);
  feedback.angle_raw = readBeU16(frame, 0);
  feedback.rpm = static_cast<int16_t>(readBeU16(frame, 2));
  feedback.current_raw = static_cast<int16_t>(readBeU16(frame, 4));
  feedback.temperature_c = frame.data[6];
  return feedback;
}

int16_t runPid(double target_rpm, double actual_rpm, double dt_s, const PidGains & gains, PidState & state)
{
  const double error = target_rpm - actual_rpm;
  const double safe_dt = dt_s > 0.0 ? dt_s : 0.0;

  state.integral += error * safe_dt;
  state.integral = clampValue(state.integral, -std::abs(gains.integral_limit), std::abs(gains.integral_limit));

  double derivative = 0.0;
  if (state.has_previous && safe_dt > 0.0) {
    derivative = (error - state.previous_error) / safe_dt;
  }
  state.previous_error = error;
  state.has_previous = true;

  const double output = gains.kp * error + gains.ki * state.integral + gains.kd * derivative;
  const double clamped = clampValue(output, -std::abs(gains.output_limit), std::abs(gains.output_limit));
  return static_cast<int16_t>(std::lround(clamped));
}

void resetPid(PidState & state)
{
  state = PidState{};
}

ChassisCommand mapJoyToCommand(
  const JoyState & drive_joy,
  const std::optional<JoyState> & yaw_joy,
  const JoyMapping & mapping,
  const MotionLimits & limits)
{
  ChassisCommand command{};

  const double vx_sign = mapping.invert_vx ? -1.0 : 1.0;
  const double vy_sign = mapping.invert_vy ? -1.0 : 1.0;
  const double wz_sign = mapping.invert_wz ? -1.0 : 1.0;

  command.vx_mps = vx_sign * applyDeadband(axisAt(drive_joy, mapping.vx_axis), mapping.deadband) *
                   limits.max_vx_mps;
  command.vy_mps = vy_sign * applyDeadband(axisAt(drive_joy, mapping.vy_axis), mapping.deadband) *
                   limits.max_vy_mps;

  const JoyState & yaw_source = yaw_joy.has_value() ? *yaw_joy : drive_joy;
  command.wz_radps = wz_sign * applyDeadband(axisAt(yaw_source, mapping.wz_axis), mapping.deadband) *
                     limits.max_wz_radps;

  command.enabled = buttonPressed(drive_joy, mapping.enable_button) ||
                    axisAt(drive_joy, mapping.enable_axis) >= mapping.enable_axis_threshold;
  command.estop_requested = buttonPressed(drive_joy, mapping.estop_button);
  return command;
}

}  // namespace rcia_engineer_chassis
