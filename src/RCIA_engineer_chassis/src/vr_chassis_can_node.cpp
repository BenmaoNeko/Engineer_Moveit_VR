#include "rcia_engineer_chassis/chassis_control.hpp"
#include "rcia_engineer_chassis/dji_can_transport.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>

namespace rcia_engineer_chassis
{
namespace
{

JoyState toJoyState(const sensor_msgs::msg::Joy & msg)
{
  JoyState state{};
  state.axes.assign(msg.axes.begin(), msg.axes.end());
  state.buttons.assign(msg.buttons.begin(), msg.buttons.end());
  return state;
}

}  // namespace

class VrChassisCanNode : public rclcpp::Node
{
public:
  VrChassisCanNode()
  : Node("vr_chassis_can_node")
  {
    can_interface_ = declare_parameter<std::string>("can_interface", "can0");
    dry_run_ = declare_parameter<bool>("dry_run", true);
    drive_joy_topic_ = declare_parameter<std::string>("drive_joy_topic", "/pico4/left_joy");
    yaw_joy_topic_ = declare_parameter<std::string>("yaw_joy_topic", "/pico4/right_joy");
    use_separate_yaw_topic_ = declare_parameter<bool>("use_separate_yaw_topic", true);
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 200.0);
    joy_timeout_ms_ = declare_parameter<int>("joy_timeout_ms", 200);
    feedback_timeout_ms_ = declare_parameter<int>("feedback_timeout_ms", 200);
    require_feedback_ = declare_parameter<bool>("require_feedback", true);

    geometry_.center_to_wheel_m = declare_parameter<double>("center_to_wheel_m", 0.274);
    geometry_.wheel_radius_m = declare_parameter<double>("wheel_radius_m", 0.075);
    limits_.max_vx_mps = declare_parameter<double>("max_vx_mps", 0.5);
    limits_.max_vy_mps = declare_parameter<double>("max_vy_mps", 0.5);
    limits_.max_wz_radps = declare_parameter<double>("max_wz_radps", 0.8);
    limits_.max_wheel_rpm = declare_parameter<double>("max_wheel_rpm", 1500.0);

    mapping_.vx_axis = declare_parameter<int>("vx_axis", 1);
    mapping_.vy_axis = declare_parameter<int>("vy_axis", 0);
    mapping_.wz_axis = declare_parameter<int>("wz_axis", 0);
    mapping_.enable_button = declare_parameter<int>("enable_button", 0);
    mapping_.enable_axis = declare_parameter<int>("enable_axis", 2);
    mapping_.enable_axis_threshold = declare_parameter<double>("enable_axis_threshold", 0.5);
    mapping_.estop_button = declare_parameter<int>("estop_button", 5);
    mapping_.deadband = declare_parameter<double>("deadband", 0.08);
    mapping_.invert_vx = declare_parameter<bool>("invert_vx", false);
    mapping_.invert_vy = declare_parameter<bool>("invert_vy", false);
    mapping_.invert_wz = declare_parameter<bool>("invert_wz", true);
    clear_estop_button_ = declare_parameter<int>("clear_estop_button", 6);

    pid_gains_.kp = declare_parameter<double>("pid_kp", 1.0);
    pid_gains_.ki = declare_parameter<double>("pid_ki", 0.0);
    pid_gains_.kd = declare_parameter<double>("pid_kd", 0.0);
    pid_gains_.integral_limit = declare_parameter<double>("pid_integral_limit", 500.0);
    pid_gains_.output_limit = declare_parameter<double>("max_current_raw", 1500.0);

    if (!dry_run_) {
      std::string error;
      if (!transport_.open(can_interface_, &error)) {
        throw std::runtime_error("failed to open " + can_interface_ + ": " + error);
      }
      RCLCPP_INFO(get_logger(), "opened SocketCAN interface %s", can_interface_.c_str());
      sendZero();
    } else {
      RCLCPP_WARN(get_logger(), "dry_run=true: CAN frames will be computed but not sent");
    }

    const auto qos = rclcpp::SensorDataQoS();
    drive_joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      drive_joy_topic_, qos,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
        last_drive_joy_ = toJoyState(*msg);
        last_drive_joy_time_ = now();
        updateEstopLatch(*last_drive_joy_);
      });

    if (use_separate_yaw_topic_) {
      yaw_joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
        yaw_joy_topic_, qos,
        [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
          last_yaw_joy_ = toJoyState(*msg);
          last_yaw_joy_time_ = now();
        });
    }

    const double safe_rate = control_rate_hz_ > 1.0 ? control_rate_hz_ : 200.0;
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / safe_rate),
      [this]() { controlTick(); });
  }

  ~VrChassisCanNode() override
  {
    sendZero();
  }

private:
  bool isFresh(const std::optional<rclcpp::Time> & stamp, int timeout_ms) const
  {
    if (!stamp.has_value()) {
      return false;
    }
    return (now() - *stamp) <= rclcpp::Duration::from_seconds(static_cast<double>(timeout_ms) / 1000.0);
  }

  void updateEstopLatch(const JoyState & joy)
  {
    if (mapping_.estop_button >= 0 && static_cast<size_t>(mapping_.estop_button) < joy.buttons.size() &&
      joy.buttons[static_cast<size_t>(mapping_.estop_button)] != 0)
    {
      estop_latched_ = true;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "chassis estop latched");
    }

    if (clear_estop_button_ >= 0 && static_cast<size_t>(clear_estop_button_) < joy.buttons.size() &&
      joy.buttons[static_cast<size_t>(clear_estop_button_)] != 0)
    {
      estop_latched_ = false;
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "chassis estop cleared");
    }
  }

  void readFeedback()
  {
    if (dry_run_ || !transport_.isOpen()) {
      return;
    }

    for (int i = 0; i < 200; ++i) {
      std::string error;
      const auto frame = transport_.receiveNonBlocking(&error);
      if (!frame.has_value()) {
        if (!error.empty()) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "CAN receive: %s", error.c_str());
        }
        return;
      }

      const auto feedback = parseDjiFeedback(*frame);
      if (feedback.has_value() && feedback->motor_index >= 0 && feedback->motor_index < 4) {
        feedback_[static_cast<size_t>(feedback->motor_index)] = *feedback;
        feedback_time_[static_cast<size_t>(feedback->motor_index)] = now();
      }
    }
  }

  bool allFeedbackFresh() const
  {
    if (dry_run_ || !require_feedback_) {
      return true;
    }
    for (const auto & stamp : feedback_time_) {
      if (!isFresh(stamp, feedback_timeout_ms_)) {
        return false;
      }
    }
    return true;
  }

  void controlTick()
  {
    readFeedback();

    const auto now_time = now();
    double dt_s = 1.0 / std::max(1.0, control_rate_hz_);
    if (last_control_time_.has_value()) {
      dt_s = (now_time - *last_control_time_).seconds();
    }
    last_control_time_ = now_time;

    const bool drive_fresh = isFresh(last_drive_joy_time_, joy_timeout_ms_);
    if (!drive_fresh || !last_drive_joy_.has_value()) {
      stopAndReset("waiting for fresh drive joy");
      return;
    }

    std::optional<JoyState> yaw_joy;
    if (use_separate_yaw_topic_ && isFresh(last_yaw_joy_time_, joy_timeout_ms_)) {
      yaw_joy = last_yaw_joy_;
    }

    const ChassisCommand command = mapJoyToCommand(*last_drive_joy_, yaw_joy, mapping_, limits_);
    if (command.estop_requested) {
      estop_latched_ = true;
    }

    if (!command.enabled || estop_latched_ || !allFeedbackFresh()) {
      stopAndReset(estop_latched_ ? "estop" : "disabled or feedback not fresh");
      return;
    }

    const auto targets = clampWheelTargets(
      computeMecanumTargets(command.vx_mps, command.vy_mps, command.wz_radps, geometry_),
      limits_.max_wheel_rpm);

    std::array<int16_t, 4> currents{};
    for (size_t i = 0; i < currents.size(); ++i) {
      const double actual_rpm = feedback_[i].has_value() ? static_cast<double>(feedback_[i]->rpm) : 0.0;
      currents[i] = runPid(targets[i], actual_rpm, dt_s, pid_gains_, pid_state_[i]);
    }

    sendCurrents(currents);
  }

  void stopAndReset(const char * reason)
  {
    for (auto & state : pid_state_) {
      resetPid(state);
    }
    sendZero();
    RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000, "zero chassis output: %s", reason);
  }

  void sendZero()
  {
    sendCurrents({0, 0, 0, 0});
  }

  void sendCurrents(const std::array<int16_t, 4> & currents)
  {
    const can_frame frame = packDjiCurrentFrame(currents);
    if (dry_run_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "dry current cmd [%d, %d, %d, %d]",
        currents[0], currents[1], currents[2], currents[3]);
      return;
    }

    std::string error;
    if (!transport_.send(frame, &error)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "CAN send failed: %s", error.c_str());
    }
  }

  std::string can_interface_;
  bool dry_run_{true};
  std::string drive_joy_topic_;
  std::string yaw_joy_topic_;
  bool use_separate_yaw_topic_{true};
  double control_rate_hz_{200.0};
  int joy_timeout_ms_{200};
  int feedback_timeout_ms_{200};
  bool require_feedback_{true};
  int clear_estop_button_{6};
  bool estop_latched_{false};

  MecanumGeometry geometry_{};
  MotionLimits limits_{};
  JoyMapping mapping_{};
  PidGains pid_gains_{};
  std::array<PidState, 4> pid_state_{};
  std::array<std::optional<DjiFeedback>, 4> feedback_{};
  std::array<std::optional<rclcpp::Time>, 4> feedback_time_{};

  std::optional<JoyState> last_drive_joy_;
  std::optional<JoyState> last_yaw_joy_;
  std::optional<rclcpp::Time> last_drive_joy_time_;
  std::optional<rclcpp::Time> last_yaw_joy_time_;
  std::optional<rclcpp::Time> last_control_time_;

  DjiCanTransport transport_{};
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr drive_joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr yaw_joy_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rcia_engineer_chassis

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rcia_engineer_chassis::VrChassisCanNode>());
  rclcpp::shutdown();
  return 0;
}
