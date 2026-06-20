#pragma once

#include <array>
#include <cstdint>
#include <linux/can.h>
#include <optional>
#include <vector>

namespace rcia_engineer_chassis
{

struct MecanumGeometry
{
  double center_to_wheel_m{0.274};
  double wheel_radius_m{0.075};
};

struct MotionLimits
{
  double max_vx_mps{0.5};
  double max_vy_mps{0.5};
  double max_wz_radps{0.8};
  double max_wheel_rpm{1500.0};
};

struct PidGains
{
  double kp{1.0};
  double ki{0.0};
  double kd{0.0};
  double integral_limit{500.0};
  double output_limit{1500.0};
};

struct PidState
{
  double integral{0.0};
  double previous_error{0.0};
  bool has_previous{false};
};

struct DjiFeedback
{
  int motor_index{0};
  uint16_t angle_raw{0};
  int16_t rpm{0};
  int16_t current_raw{0};
  uint8_t temperature_c{0};
};

struct JoyMapping
{
  int vx_axis{1};
  int vy_axis{0};
  int wz_axis{0};
  int enable_button{0};
  int enable_axis{2};
  double enable_axis_threshold{0.5};
  int estop_button{5};
  double deadband{0.08};
  bool invert_vx{false};
  bool invert_vy{false};
  bool invert_wz{true};
};

struct JoyState
{
  std::vector<double> axes;
  std::vector<int> buttons;
};

struct ChassisCommand
{
  double vx_mps{0.0};
  double vy_mps{0.0};
  double wz_radps{0.0};
  bool enabled{false};
  bool estop_requested{false};
};

double clampValue(double value, double min_value, double max_value);
double applyDeadband(double value, double deadband);

std::array<double, 4> computeMecanumTargets(
  double vx_mps, double vy_mps, double wz_radps, const MecanumGeometry & geometry);

std::array<double, 4> clampWheelTargets(
  const std::array<double, 4> & wheel_rpm, double max_abs_rpm);

can_frame packDjiCurrentFrame(const std::array<int16_t, 4> & currents);
std::optional<DjiFeedback> parseDjiFeedback(const can_frame & frame);

int16_t runPid(double target_rpm, double actual_rpm, double dt_s, const PidGains & gains, PidState & state);
void resetPid(PidState & state);

ChassisCommand mapJoyToCommand(
  const JoyState & drive_joy,
  const std::optional<JoyState> & yaw_joy,
  const JoyMapping & mapping,
  const MotionLimits & limits);

}  // namespace rcia_engineer_chassis
