// =============================================================================
//  Copyright (c) 2026 Phanerox. All rights reserved.
// =============================================================================
#ifndef EC_CONTROLLER_CONTROLLER_BASE_H_
#define EC_CONTROLLER_CONTROLLER_BASE_H_

#include <array>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>

namespace ec
{

// Lightweight joint data structure
struct JointState
{
  double position {0.0};
  double velocity {0.0};
  double effort {0.0};
};

struct JointCommand
{
  double position {0.0};
  double velocity {0.0};
  double effort {0.0};
  double kp {0.0};
  double kd {0.0};
  double torque_mode {0.0};
};

/**
 * @brief Optimized base class for controllers
 */
class ControllerBase : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

protected:
  virtual void onUpdate(const rclcpp::Time & time, const rclcpp::Duration & period) = 0;

  // Direct access to joint states
  const JointState & jointState(size_t index) const {return joint_states_[index];}
  size_t jointCount() const {return joint_names_.size();}

  // Direct access to joint commands
  JointCommand & jointCommand(size_t index) {return joint_commands_[index];}

  inline rclcpp::Logger logger() const {return get_node()->get_logger();}

  static std::string defaultLogDirectory();
  bool isCoupledJoint(const std::string & name) const;
  std::vector<std::string> joint_names_;

private:
  template<typename JointValues>
  struct JointInterface
  {
    const char * name;
    double JointValues::* value;
  };

  static constexpr std::array<JointInterface<JointState>, 3> kStateInterfaces{{
    {"position", &JointState::position},
    {"velocity", &JointState::velocity},
    {"effort", &JointState::effort},
  }};
  static constexpr std::array<JointInterface<JointCommand>, 6> kCommandInterfaces{{
    {"position", &JointCommand::position},
    {"velocity", &JointCommand::velocity},
    {"effort", &JointCommand::effort},
    {"kp", &JointCommand::kp},
    {"kd", &JointCommand::kd},
    {"torque_mode", &JointCommand::torque_mode},
  }};

  void buildIndexMap();

  std::vector<std::string> coupled_joints_;
  std::vector<JointState> joint_states_;
  std::vector<JointCommand> joint_commands_;

  std::vector<std::array<size_t, kStateInterfaces.size()>> state_indices_;
  std::vector<std::array<size_t, kCommandInterfaces.size()>> command_indices_;
};

} // namespace ec

#endif  // EC_CONTROLLER_CONTROLLER_BASE_H_
