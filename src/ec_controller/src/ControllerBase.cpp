// =============================================================================
//  Copyright (c) 2026 Phanerox. All rights reserved.
// =============================================================================

#include "ec_controller/ControllerBase.h"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <unordered_map>

namespace ec
{

std::string ControllerBase::defaultLogDirectory()
{
  const auto * home = std::getenv("HOME");
  const auto root = home && *home ? std::filesystem::path(home) : std::filesystem::path{};
  return (root / "log" / "hunter130").string();
}

controller_interface::CallbackReturn ControllerBase::on_init()
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ControllerBase::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto node = get_node();
  node->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{});
  joint_names_ = node->get_parameter("joints").as_string_array();

  coupled_joints_ = node->declare_parameter<std::vector<std::string>>("coupled_joints", {
    "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_roll_joint", "waist_pitch_joint",
  });

  const size_t n = joint_names_.size();

  // Pre-allocate buffers
  joint_states_.resize(n);
  joint_commands_.resize(n);

  return controller_interface::CallbackReturn::SUCCESS;
}

bool ControllerBase::isCoupledJoint(const std::string & name) const
{
  return std::find(coupled_joints_.begin(), coupled_joints_.end(), name) != coupled_joints_.end();
}

controller_interface::CallbackReturn ControllerBase::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  buildIndexMap();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ControllerBase::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

namespace
{
constexpr size_t kMissingInterface = std::numeric_limits<size_t>::max();

template<typename Interfaces>
controller_interface::InterfaceConfiguration jointInterfaces(
  const std::vector<std::string> & joints, const Interfaces & interfaces)
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(joints.size() * interfaces.size());
  for (const auto & joint : joints) {
    for (const auto & interface : interfaces) {
      config.names.push_back(joint + "/" + interface.name);
    }
  }
  return config;
}
}  // namespace

void ControllerBase::buildIndexMap()
{
  const auto bind = [this](const auto & loaned, const auto & interfaces, auto & indices) {
      std::unordered_map<std::string, size_t> by_name;
      by_name.reserve(loaned.size());
      for (size_t i = 0; i < loaned.size(); ++i) {
        by_name[loaned[i].get_name()] = i;
      }

      indices.resize(joint_names_.size());
      for (size_t j = 0; j < joint_names_.size(); ++j) {
        const auto prefix = joint_names_[j] + "/";
        for (size_t i = 0; i < interfaces.size(); ++i) {
          const auto found = by_name.find(prefix + interfaces[i].name);
          indices[j][i] = found == by_name.end() ? kMissingInterface : found->second;
        }
      }
    };

  bind(state_interfaces_, kStateInterfaces, state_indices_);
  bind(command_interfaces_, kCommandInterfaces, command_indices_);
}

controller_interface::InterfaceConfiguration ControllerBase::command_interface_configuration() const
{
  return jointInterfaces(joint_names_, kCommandInterfaces);
}

controller_interface::InterfaceConfiguration ControllerBase::state_interface_configuration() const
{
  return jointInterfaces(joint_names_, kStateInterfaces);
}

controller_interface::return_type ControllerBase::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  for (size_t j = 0; j < joint_names_.size(); ++j) {
    for (size_t i = 0; i < kStateInterfaces.size(); ++i) {
      const auto index = state_indices_[j][i];
      joint_states_[j].*kStateInterfaces[i].value = index == kMissingInterface ?
        0.0 : state_interfaces_[index].get_optional().value_or(0.0);
    }
  }

  std::fill(joint_commands_.begin(), joint_commands_.end(), JointCommand{});
  onUpdate(time, period);

  for (size_t j = 0; j < joint_names_.size(); ++j) {
    for (size_t i = 0; i < kCommandInterfaces.size(); ++i) {
      const auto index = command_indices_[j][i];
      if (index != kMissingInterface) {
        (void)command_interfaces_[index].set_value(joint_commands_[j].*kCommandInterfaces[i].value);
      }
    }
  }

  return controller_interface::return_type::OK;
}

}  // namespace ec
