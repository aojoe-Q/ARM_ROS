#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

namespace dm_mc02_hardware
{

class GravityCompensationController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr std::array<const char *, 6> JOINT_NAMES = {
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  Eigen::VectorXd configuration_;
  std::array<pinocchio::JointIndex, 6> model_joint_ids_{};
  pinocchio::JointIndex gripper_joint_id_ = 0;
  pinocchio::JointIndex gripper_q_index_ = 0;
  double gripper_position_m_ = 0.005;
  std::array<pinocchio::JointIndex, 6> q_indices_{};
  std::array<pinocchio::JointIndex, 6> velocity_indices_{};
  std::array<double, 6> effort_limits_nm_{};
  std::array<double, 6> effort_slew_limits_nm_s_{};
  std::array<double, 6> previous_efforts_nm_{};
  std::atomic<bool> gravity_compensation_enabled_{false};
  std::atomic<double> gravity_scale_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;

  void write_zero_efforts();
  bool torque_limits_configured() const;
};

}  // namespace dm_mc02_hardware
