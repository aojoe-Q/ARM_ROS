#include "dm_mc02_hardware/gravity_compensation_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace dm_mc02_hardware
{

controller_interface::CallbackReturn GravityCompensationController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>(
      "joints", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    auto_declare<std::string>("urdf_path", "");
    auto_declare<double>("gripper_position_m", 0.005);
    auto_declare<std::vector<double>>("gravity_m_s2", {0.0, 0.0, -9.81});
    auto_declare<double>("gravity_scale", 0.0);
    auto_declare<bool>("gravity_compensation_enabled", false);
    auto_declare<std::vector<double>>("effort_limits_nm", std::vector<double>(6, 0.0));
    auto_declare<std::vector<double>>("effort_slew_limits_nm_s", std::vector<double>(6, 0.0));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter initialization failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
GravityCompensationController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto * joint : JOINT_NAMES) {
    config.names.emplace_back(std::string(joint) + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return config;
}

controller_interface::InterfaceConfiguration
GravityCompensationController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto * joint : JOINT_NAMES) {
    config.names.emplace_back(std::string(joint) + "/" + hardware_interface::HW_IF_POSITION);
  }
  return config;
}

controller_interface::CallbackReturn GravityCompensationController::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    const auto joints = get_node()->get_parameter("joints").as_string_array();
    if (joints.size() != JOINT_NAMES.size()) {
      throw std::invalid_argument("joints must list joint1 through joint6");
    }
    for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i) {
      if (joints[i] != JOINT_NAMES[i]) {
        throw std::invalid_argument("joints must be ordered joint1 through joint6");
      }
    }

    std::string urdf_path = get_node()->get_parameter("urdf_path").as_string();
    if (urdf_path.empty()) {
      urdf_path = ament_index_cpp::get_package_share_directory("test_robot") +
        "/urdf/test_robot.urdf";
    }
    const double gripper_position = get_node()->get_parameter("gripper_position_m").as_double();
    const auto gravity = get_node()->get_parameter("gravity_m_s2").as_double_array();
    if (!std::isfinite(gripper_position) || gravity.size() != 3 ||
        !std::all_of(gravity.begin(), gravity.end(), [](double value) { return std::isfinite(value); })) {
      throw std::invalid_argument("gripper position and gravity vector must be finite");
    }
    gripper_position_m_ = gripper_position;

    pinocchio::urdf::buildModel(urdf_path, model_, false, true);
    if (model_.nq != 7 || model_.nv != 7) {
      throw std::invalid_argument("URDF model with mimic joints must have seven independent coordinates");
    }
    model_.gravity.linear() = Eigen::Vector3d(gravity[0], gravity[1], gravity[2]);
    configuration_ = pinocchio::neutral(model_);
    gripper_joint_id_ = model_.getJointId("joint8");
    if (gripper_joint_id_ == 0 || model_.nqs[gripper_joint_id_] != 1 ||
        model_.nvs[gripper_joint_id_] != 1) {
      throw std::invalid_argument("Pinocchio mimic model is missing scalar joint8");
    }
    gripper_q_index_ = model_.idx_qs[gripper_joint_id_];
    if (gripper_position < model_.lowerPositionLimit[gripper_q_index_] ||
        gripper_position > model_.upperPositionLimit[gripper_q_index_]) {
      throw std::invalid_argument("gripper_position_m must be within the joint8 URDF limits");
    }
    configuration_[gripper_q_index_] = gripper_position;
    for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i) {
      model_joint_ids_[i] = model_.getJointId(JOINT_NAMES[i]);
      if (model_joint_ids_[i] == 0 || model_.nqs[model_joint_ids_[i]] != 1 ||
          model_.nvs[model_joint_ids_[i]] != 1) {
        throw std::invalid_argument("URDF reduced model is missing " + std::string(JOINT_NAMES[i]));
      }
      q_indices_[i] = model_.idx_qs[model_joint_ids_[i]];
      velocity_indices_[i] = model_.idx_vs[model_joint_ids_[i]];
    }
    data_ = std::make_unique<pinocchio::Data>(model_);

    const auto limits = get_node()->get_parameter("effort_limits_nm").as_double_array();
    const auto slew_limits = get_node()->get_parameter("effort_slew_limits_nm_s").as_double_array();
    if (limits.size() != JOINT_NAMES.size() || slew_limits.size() != JOINT_NAMES.size()) {
      throw std::invalid_argument("effort limits and slew limits must each contain six values");
    }
    for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i) {
      if (!std::isfinite(limits[i]) || limits[i] < 0.0 ||
          !std::isfinite(slew_limits[i]) || slew_limits[i] < 0.0) {
        throw std::invalid_argument("effort limits and slew limits must be finite and non-negative");
      }
      effort_limits_nm_[i] = limits[i];
      effort_slew_limits_nm_s_[i] = slew_limits[i];
    }
    previous_efforts_nm_.fill(0.0);

    const double scale = get_node()->get_parameter("gravity_scale").as_double();
    const bool enabled = get_node()->get_parameter("gravity_compensation_enabled").as_bool();
    if (!std::isfinite(scale) || scale < 0.0 || scale > 1.0) {
      throw std::invalid_argument("gravity_scale must be between 0 and 1");
    }
    gravity_scale_.store(scale);
    gravity_compensation_enabled_.store(enabled);
    if (enabled && (!torque_limits_configured() || scale <= 0.0)) {
      throw std::invalid_argument(
        "enabling gravity compensation requires a positive scale and six positive effort and slew limits");
    }

    parameter_callback_ = get_node()->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        bool next_enabled = gravity_compensation_enabled_.load();
        double next_scale = gravity_scale_.load();
        for (const auto & parameter : parameters) {
          if (parameter.get_name() == "gravity_compensation_enabled") {
            next_enabled = parameter.as_bool();
          } else if (parameter.get_name() == "gravity_scale") {
            next_scale = parameter.as_double();
          }
        }
        rcl_interfaces::msg::SetParametersResult result;
        if (!std::isfinite(next_scale) || next_scale < 0.0 || next_scale > 1.0 ||
            (next_enabled && (!torque_limits_configured() || next_scale <= 0.0))) {
          result.successful = false;
          result.reason = "enable requires gravity_scale in (0, 1] and six positive torque and slew limits";
          return result;
        }
        gravity_scale_.store(next_scale);
        gravity_compensation_enabled_.store(next_enabled);
        result.successful = true;
        return result;
      });

    RCLCPP_INFO(get_node()->get_logger(),
      "Loaded Pinocchio gravity model from %s with joint8 locked at %.6f m",
      urdf_path.c_str(), gripper_position);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Gravity controller configure failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GravityCompensationController::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (command_interfaces_.size() != JOINT_NAMES.size() || state_interfaces_.size() != JOINT_NAMES.size()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Expected six effort commands and six position states");
    return controller_interface::CallbackReturn::ERROR;
  }
  for (const auto & state_interface : state_interfaces_) {
    if (!std::isfinite(state_interface.get_value())) {
      RCLCPP_ERROR(get_node()->get_logger(), "Cannot activate with invalid joint position feedback");
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  previous_efforts_nm_.fill(0.0);
  write_zero_efforts();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GravityCompensationController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  write_zero_efforts();
  previous_efforts_nm_.fill(0.0);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type GravityCompensationController::update(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (command_interfaces_.size() != JOINT_NAMES.size() || state_interfaces_.size() != JOINT_NAMES.size()) {
    return controller_interface::return_type::ERROR;
  }

  const bool enabled = gravity_compensation_enabled_.load();
  const double scale = gravity_scale_.load();
  const double period_seconds = period.seconds();
  if (!enabled || scale <= 0.0 || !std::isfinite(period_seconds) || period_seconds <= 0.0) {
    write_zero_efforts();
    previous_efforts_nm_.fill(0.0);
    return controller_interface::return_type::OK;
  }

  for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i) {
    const double position = state_interfaces_[i].get_value();
    if (!std::isfinite(position)) {
      write_zero_efforts();
      previous_efforts_nm_.fill(0.0);
      return controller_interface::return_type::OK;
    }
    configuration_[q_indices_[i]] = position;
  }
  configuration_[gripper_q_index_] = gripper_position_m_;

  const auto & gravity_efforts = pinocchio::computeGeneralizedGravity(model_, *data_, configuration_);
  for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i) {
    const double requested = gravity_efforts[velocity_indices_[i]] * scale;
    if (!std::isfinite(requested)) {
      write_zero_efforts();
      previous_efforts_nm_.fill(0.0);
      return controller_interface::return_type::OK;
    }
    const double limited = std::clamp(requested, -effort_limits_nm_[i], effort_limits_nm_[i]);
    const double max_delta = effort_slew_limits_nm_s_[i] * period_seconds;
    const double effort = previous_efforts_nm_[i] +
      std::clamp(limited - previous_efforts_nm_[i], -max_delta, max_delta);
    command_interfaces_[i].set_value(effort);
    previous_efforts_nm_[i] = effort;
  }
  return controller_interface::return_type::OK;
}

void GravityCompensationController::write_zero_efforts()
{
  for (auto & command_interface : command_interfaces_) {
    command_interface.set_value(0.0);
  }
}

bool GravityCompensationController::torque_limits_configured() const
{
  for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i) {
    if (effort_limits_nm_[i] <= 0.0 || effort_slew_limits_nm_s_[i] <= 0.0) {
      return false;
    }
  }
  return true;
}

}  // namespace dm_mc02_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  dm_mc02_hardware::GravityCompensationController, controller_interface::ControllerInterface)
