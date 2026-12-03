// =============================================================================
//  Copyright (c) 2026 Phanerox. All rights reserved.
// =============================================================================

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include "ec_controller/ControllerBase.h"

namespace ec
{

class StandController : public ControllerBase {
public:
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override
  {
    auto ret = ControllerBase::on_configure(previous_state);
    if (ret != controller_interface::CallbackReturn::SUCCESS) {return ret;}

    auto node = get_node();
    node->declare_parameter<std::vector<double>>("stand_pos", std::vector<double>{});
    node->declare_parameter<std::vector<double>>("stand_kp", std::vector<double>{});
    node->declare_parameter<std::vector<double>>("stand_kd", std::vector<double>{});
    max_position_speed_ = node->declare_parameter<double>("stand_max_position_speed", 0.50);

    stand_pos_ = node->get_parameter("stand_pos").as_double_array();
    stand_kp_ = node->get_parameter("stand_kp").as_double_array();
    stand_kd_ = node->get_parameter("stand_kd").as_double_array();

    const size_t n = jointCount();
    if (stand_pos_.size() < n || stand_kp_.size() < n || stand_kd_.size() < n) {
      RCLCPP_ERROR(logger(),
          "Parameter array size mismatch: expected %zu, got pos=%zu kp=%zu kd=%zu",
                   n, stand_pos_.size(), stand_kp_.size(), stand_kd_.size());
      return controller_interface::CallbackReturn::ERROR;
    }
    if (!std::isfinite(max_position_speed_) || max_position_speed_ <= 0.0) {
      RCLCPP_ERROR(logger(), "stand_max_position_speed must be positive and finite (rad/s)");
      return controller_interface::CallbackReturn::ERROR;
    }
    if (!std::all_of(stand_pos_.begin(), stand_pos_.begin() + n, [](double position) {
      return std::isfinite(position);
    })) {
      RCLCPP_ERROR(logger(), "stand_pos must contain finite joint positions");
      return controller_interface::CallbackReturn::ERROR;
    }
    start_pos_.resize(n);

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override
  {
    auto ret = ControllerBase::on_activate(previous_state);
    if (ret != controller_interface::CallbackReturn::SUCCESS) {return ret;}

    double max_displacement = 0.0;
    for (size_t i = 0; i < jointCount(); ++i) {
      const auto name = joint_names_[i] + "/position";
      const auto interface = std::find_if(
        state_interfaces_.begin(), state_interfaces_.end(),
        [&](const auto & state) {return state.get_name() == name;});
      if (interface == state_interfaces_.end()) {
        RCLCPP_ERROR(logger(), "Stand activation requires feedback from %s", name.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
      const auto position = interface->get_optional();
      if (!position || !std::isfinite(*position)) {
        RCLCPP_ERROR(logger(), "Non-finite or unavailable stand activation feedback from %s", name.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
      start_pos_[i] = *position;
      max_displacement = std::max(max_displacement, std::abs(stand_pos_[i] - start_pos_[i]));
    }
    transition_duration_ = max_displacement / max_position_speed_;
    if (!std::isfinite(transition_duration_)) {
      RCLCPP_ERROR(logger(), "Stand activation produced an invalid transition duration");
      return controller_interface::CallbackReturn::ERROR;
    }
    elapsed_ = 0.0;
    first_update_ = true;
    return controller_interface::CallbackReturn::SUCCESS;
  }

protected:
  void onUpdate(const rclcpp::Time & /*time*/, const rclcpp::Duration & period) override
  {
    if (first_update_) {
      first_update_ = false;
    } else {
      // Bound the advance after a delayed control cycle as well as the nominal rate.
      constexpr double max_period = 0.02;
      elapsed_ = std::min(transition_duration_, elapsed_ + std::clamp(period.seconds(), 0.0, max_period));
    }
    const double progress = elapsed_ < transition_duration_ ? elapsed_ / transition_duration_ : 1.0;
    const size_t n = jointCount();
    for (size_t i = 0; i < n; ++i) {
      auto & cmd = jointCommand(i);
      cmd.position = progress < 1.0 ? start_pos_[i] + progress * (stand_pos_[i] - start_pos_[i]) : stand_pos_[i];
      cmd.velocity = 0.0;
      cmd.effort = 0.0;
      cmd.kp = stand_kp_[i];
      cmd.kd = stand_kd_[i];
      cmd.torque_mode = isCoupledJoint(joint_names_[i]) ? 2.0 : 0.0;
    }
  }

private:
  std::vector<double> stand_pos_;
  std::vector<double> stand_kp_;
  std::vector<double> stand_kd_;
  std::vector<double> start_pos_;
  double max_position_speed_ {0.50};
  double transition_duration_ {0.0};
  double elapsed_ {0.0};
  bool first_update_ {true};
};

} // namespace ec

PLUGINLIB_EXPORT_CLASS(ec::StandController, controller_interface::ControllerInterface)
