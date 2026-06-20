#pragma once

#include <algorithm>
#include <cstddef>

#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace moveit_servo
{

inline bool copyLastCommandPositionsToJointState(const trajectory_msgs::msg::JointTrajectory& command,
                                                 sensor_msgs::msg::JointState& joint_state)
{
  if (command.points.empty()) {
    return false;
  }

  const auto& point = command.points.back();
  if (command.joint_names.size() != point.positions.size() ||
      joint_state.name.size() != joint_state.position.size()) {
    return false;
  }

  auto updated_positions = joint_state.position;
  for (std::size_t i = 0; i < joint_state.name.size(); ++i) {
    const auto joint_it = std::find(command.joint_names.begin(), command.joint_names.end(), joint_state.name[i]);
    if (joint_it == command.joint_names.end()) {
      return false;
    }
    const auto command_index = static_cast<std::size_t>(std::distance(command.joint_names.begin(), joint_it));
    updated_positions[i] = point.positions[command_index];
  }

  joint_state.position = updated_positions;
  return true;
}

}  // namespace moveit_servo
