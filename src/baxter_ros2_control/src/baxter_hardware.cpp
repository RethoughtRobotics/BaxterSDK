// Copyright 2026 Andnet DeBoer
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "baxter_ros2_control/baxter_hardware.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace baxter_ros2_control
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
std::string param_or(
  const std::unordered_map<std::string, std::string> & params,
  const std::string & key,
  const std::string & fallback)
{
  const auto it = params.find(key);
  return it != params.end() ? it->second : fallback;
}

int32_t to_baxter_mode(ControlMode mode)
{
  switch (mode) {
    case ControlMode::kVelocity:
      return baxter_core_msgs::msg::JointCommand::VELOCITY_MODE;
    case ControlMode::kEffort:
      return baxter_core_msgs::msg::JointCommand::TORQUE_MODE;
    case ControlMode::kPosition:
    default:
      return baxter_core_msgs::msg::JointCommand::POSITION_MODE;
  }
}
}  // namespace

BaxterSystemHardware::~BaxterSystemHardware()
{
  stop_bridge();
}

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
CallbackReturn BaxterSystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
#else
CallbackReturn BaxterSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
#endif

  joint_states_topic_ =
    param_or(info_.hardware_parameters, "joint_states_topic", "/robot/joint_states");
  left_command_topic_ =
    param_or(info_.hardware_parameters, "left_command_topic", "/robot/limb/left/joint_command");
  right_command_topic_ =
    param_or(info_.hardware_parameters, "right_command_topic", "/robot/limb/right/joint_command");

  joint_names_.clear();
  joint_index_.clear();
  left_arm_ = ArmGroup{};
  left_arm_.prefix = "left_";
  right_arm_ = ArmGroup{};
  right_arm_.prefix = "right_";

  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const std::string & name = info_.joints[i].name;
    joint_names_.push_back(name);
    joint_index_[name] = i;
    if (name.rfind(left_arm_.prefix, 0) == 0) {
      left_arm_.indices.push_back(i);
      left_arm_.joint_names.push_back(name);
    } else if (name.rfind(right_arm_.prefix, 0) == 0) {
      right_arm_.indices.push_back(i);
      right_arm_.joint_names.push_back(name);
    } else {
      RCLCPP_ERROR(
        rclcpp::get_logger("baxter_ros2_control"),
        "Joint '%s' does not match left_* or right_* arm prefix", name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  if (joint_names_.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("baxter_ros2_control"), "No joints configured");
    return CallbackReturn::ERROR;
  }

  const std::size_t n = joint_names_.size();
  rx_pos_.assign(n, 0.0);
  rx_vel_.assign(n, 0.0);
  rx_eff_.assign(n, 0.0);
  pos_state_.assign(n, 0.0);
  vel_state_.assign(n, 0.0);
  eff_state_.assign(n, 0.0);
  pos_cmd_.assign(n, 0.0);
  vel_cmd_.assign(n, 0.0);
  eff_cmd_.assign(n, 0.0);
  rx_received_ = false;
  state_synced_ = false;
  return CallbackReturn::SUCCESS;
}

#if !HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
std::vector<hardware_interface::StateInterface> BaxterSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_state_[i]);
    interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_state_[i]);
    interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &eff_state_[i]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> BaxterSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_cmd_[i]);
    interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_cmd_[i]);
    interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &eff_cmd_[i]);
  }
  return interfaces;
}
#endif

CallbackReturn BaxterSystemHardware::on_configure(const rclcpp_lifecycle::State &)
{
  stop_bridge();

  rclcpp::NodeOptions opts;
  opts.use_global_arguments(false);
  bridge_node_ = std::make_shared<rclcpp::Node>("baxter_hardware_bridge", opts);
  bridge_exec_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();

  const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  joint_state_sub_ = bridge_node_->create_subscription<sensor_msgs::msg::JointState>(
    joint_states_topic_, state_qos,
    std::bind(&BaxterSystemHardware::on_joint_states, this, std::placeholders::_1));

  if (!left_arm_.indices.empty()) {
    left_arm_.cmd_pub = bridge_node_->create_publisher<baxter_core_msgs::msg::JointCommand>(
      left_command_topic_, rclcpp::QoS(1));
    left_arm_.in_collision = false;
    left_arm_.collision_summary.clear();
    left_arm_.collision_sub =
      bridge_node_->create_subscription<baxter_core_msgs::msg::CollisionAvoidanceState>(
      "/robot/limb/left/collision_avoidance_state", state_qos,
      [this](const baxter_core_msgs::msg::CollisionAvoidanceState::ConstSharedPtr & msg) {
        on_collision_state(left_arm_, "left", msg);
      });
  }
  if (!right_arm_.indices.empty()) {
    right_arm_.cmd_pub = bridge_node_->create_publisher<baxter_core_msgs::msg::JointCommand>(
      right_command_topic_, rclcpp::QoS(1));
    right_arm_.in_collision = false;
    right_arm_.collision_summary.clear();
    right_arm_.collision_sub =
      bridge_node_->create_subscription<baxter_core_msgs::msg::CollisionAvoidanceState>(
      "/robot/limb/right/collision_avoidance_state", state_qos,
      [this](const baxter_core_msgs::msg::CollisionAvoidanceState::ConstSharedPtr & msg) {
        on_collision_state(right_arm_, "right", msg);
      });
  }

  bridge_exec_->add_node(bridge_node_);
  bridge_thread_ = std::thread([this]() {bridge_exec_->spin();});
  return CallbackReturn::SUCCESS;
}

CallbackReturn BaxterSystemHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_bridge();
  return CallbackReturn::SUCCESS;
}

CallbackReturn BaxterSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  const std::size_t n = joint_names_.size();
  pos_state_handles_.assign(n, nullptr);
  vel_state_handles_.assign(n, nullptr);
  eff_state_handles_.assign(n, nullptr);
  pos_cmd_handles_.assign(n, nullptr);
  vel_cmd_handles_.assign(n, nullptr);
  eff_cmd_handles_.assign(n, nullptr);
  for (std::size_t i = 0; i < n; ++i) {
    const std::string & j = joint_names_[i];
    if (has_state(j + "/position")) {
      pos_state_handles_[i] = get_state_interface_handle(j + "/position");
    }
    if (has_state(j + "/velocity")) {
      vel_state_handles_[i] = get_state_interface_handle(j + "/velocity");
    }
    if (has_state(j + "/effort")) {
      eff_state_handles_[i] = get_state_interface_handle(j + "/effort");
    }
    if (has_command(j + "/position")) {
      pos_cmd_handles_[i] = get_command_interface_handle(j + "/position");
    }
    if (has_command(j + "/velocity")) {
      vel_cmd_handles_[i] = get_command_interface_handle(j + "/velocity");
    }
    if (has_command(j + "/effort")) {
      eff_cmd_handles_[i] = get_command_interface_handle(j + "/effort");
    }
  }
#endif

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_synced_ = rx_received_;
    if (rx_received_) {
      pos_state_ = rx_pos_;
      vel_state_ = rx_vel_;
      eff_state_ = rx_eff_;
      pos_cmd_ = pos_state_;
    }
  }
  std::fill(vel_cmd_.begin(), vel_cmd_.end(), 0.0);
  std::fill(eff_cmd_.begin(), eff_cmd_.end(), 0.0);
  left_arm_.active_mode = ControlMode::kPosition;
  right_arm_.active_mode = ControlMode::kPosition;

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (pos_cmd_handles_[i]) {
      set_command(pos_cmd_handles_[i], pos_cmd_[i], false);
    }
    if (vel_cmd_handles_[i]) {
      set_command(vel_cmd_handles_[i], 0.0, false);
    }
    if (eff_cmd_handles_[i]) {
      set_command(eff_cmd_handles_[i], 0.0, false);
    }
  }
#endif

  active_.store(true);
  return CallbackReturn::SUCCESS;
}

CallbackReturn BaxterSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_.store(false);
  return CallbackReturn::SUCCESS;
}

bool BaxterSystemHardware::parse_interface(
  const std::string & full_name, std::string & joint, ControlMode & mode)
{
  const auto slash = full_name.rfind('/');
  if (slash == std::string::npos || slash == 0) {
    return false;
  }
  joint = full_name.substr(0, slash);
  const std::string iface = full_name.substr(slash + 1);
  if (iface == hardware_interface::HW_IF_POSITION) {
    mode = ControlMode::kPosition;
    return true;
  }
  if (iface == hardware_interface::HW_IF_VELOCITY) {
    mode = ControlMode::kVelocity;
    return true;
  }
  if (iface == hardware_interface::HW_IF_EFFORT) {
    mode = ControlMode::kEffort;
    return true;
  }
  return false;
}

return_type BaxterSystemHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> &)
{
  bool left_seen = false;
  bool right_seen = false;
  ControlMode left_mode = left_arm_.active_mode;
  ControlMode right_mode = right_arm_.active_mode;

  // If a controller claims multiple interfaces per joint (e.g. position + velocity),
  // prefer position > velocity > effort; reject mixed exclusive modes within an arm.
  std::unordered_map<std::string, int> arm_mask;
  for (const auto & key : start_interfaces) {
    std::string joint;
    ControlMode mode;
    if (!parse_interface(key, joint, mode)) {
      return return_type::ERROR;
    }
    const auto it = joint_index_.find(joint);
    if (it == joint_index_.end()) {
      return return_type::ERROR;
    }
    const std::string arm = (joint.rfind(left_arm_.prefix, 0) == 0) ? "left" : "right";
    arm_mask[joint] |= (1 << static_cast<int>(mode));
    (void)arm;
  }

  for (const auto & [joint, mask] : arm_mask) {
    ControlMode joint_mode = ControlMode::kPosition;
    if (mask & (1 << static_cast<int>(ControlMode::kPosition))) {
      joint_mode = ControlMode::kPosition;
    } else if (mask & (1 << static_cast<int>(ControlMode::kVelocity))) {
      joint_mode = ControlMode::kVelocity;
    } else {
      joint_mode = ControlMode::kEffort;
    }

    if (joint.rfind(left_arm_.prefix, 0) == 0) {
      if (!left_seen) {
        left_mode = joint_mode;
        left_seen = true;
      } else if (left_mode != joint_mode) {
        return return_type::ERROR;
      }
    } else {
      if (!right_seen) {
        right_mode = joint_mode;
        right_seen = true;
      } else if (right_mode != joint_mode) {
        return return_type::ERROR;
      }
    }
  }

  left_arm_.pending_mode = left_seen ? left_mode : left_arm_.active_mode;
  right_arm_.pending_mode = right_seen ? right_mode : right_arm_.active_mode;
  return return_type::OK;
}

return_type BaxterSystemHardware::perform_command_mode_switch(
  const std::vector<std::string> &, const std::vector<std::string> &)
{
  left_arm_.active_mode = left_arm_.pending_mode;
  right_arm_.active_mode = right_arm_.pending_mode;
  return return_type::OK;
}

void BaxterSystemHardware::on_collision_state(
  ArmGroup & arm, const char * side,
  const baxter_core_msgs::msg::CollisionAvoidanceState::ConstSharedPtr & msg)
{
  const bool active_collision = msg->other_arm || !msg->collision_object.empty();
  if (!active_collision) {
    if (arm.in_collision && active_.load()) {
      RCLCPP_INFO(
        bridge_node_->get_logger(),
        "Baxter onboard collision avoidance cleared on %s arm", side);
    }
    arm.in_collision = false;
    arm.collision_summary.clear();
    return;
  }

  std::string summary;
  for (std::size_t i = 0; i < msg->collision_object.size(); ++i) {
    if (i > 0) {
      summary += ", ";
    }
    summary += msg->collision_object[i];
  }
  if (msg->other_arm) {
    summary += summary.empty() ? "other_arm" : ", other_arm";
  }

  if (active_.load() && (!arm.in_collision || arm.collision_summary != summary)) {
    RCLCPP_WARN(
      bridge_node_->get_logger(),
      "Baxter onboard collision avoidance active on %s arm (%s) - commands may be held back",
      side, summary.c_str());
  }
  arm.in_collision = true;
  arm.collision_summary = summary;
}

void BaxterSystemHardware::on_joint_states(
  const sensor_msgs::msg::JointState::ConstSharedPtr & msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  bool matched = false;
  for (std::size_t i = 0; i < msg->name.size(); ++i) {
    const auto it = joint_index_.find(msg->name[i]);
    if (it == joint_index_.end()) {
      continue;
    }
    const std::size_t idx = it->second;
    if (i < msg->position.size()) {
      rx_pos_[idx] = msg->position[i];
    }
    if (i < msg->velocity.size()) {
      rx_vel_[idx] = msg->velocity[i];
    }
    if (i < msg->effort.size()) {
      rx_eff_[idx] = msg->effort[i];
    }
    matched = true;
  }
  if (matched) {
    rx_received_ = true;
  }
}

return_type BaxterSystemHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  bool newly_synced = false;
  {
    std::unique_lock<std::mutex> lock(state_mutex_, std::try_to_lock);
    if (!lock.owns_lock() || !rx_received_) {
      return return_type::OK;
    }
    pos_state_ = rx_pos_;
    vel_state_ = rx_vel_;
    eff_state_ = rx_eff_;
    if (!state_synced_) {
      pos_cmd_ = pos_state_;
      state_synced_ = true;
      newly_synced = true;
    }
  }

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (pos_state_handles_[i]) {
      set_state(pos_state_handles_[i], pos_state_[i], false);
    }
    if (vel_state_handles_[i]) {
      set_state(vel_state_handles_[i], vel_state_[i], false);
    }
    if (eff_state_handles_[i]) {
      set_state(eff_state_handles_[i], eff_state_[i], false);
    }
    if (newly_synced && pos_cmd_handles_[i]) {
      set_command(pos_cmd_handles_[i], pos_cmd_[i], false);
    }
  }
#else
  (void)newly_synced;
#endif
  return return_type::OK;
}

return_type BaxterSystemHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_.load() || !state_synced_) {
    return return_type::OK;
  }

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (pos_cmd_handles_[i]) {
      get_command(pos_cmd_handles_[i], pos_cmd_[i], false);
    }
    if (vel_cmd_handles_[i]) {
      get_command(vel_cmd_handles_[i], vel_cmd_[i], false);
    }
    if (eff_cmd_handles_[i]) {
      get_command(eff_cmd_handles_[i], eff_cmd_[i], false);
    }
  }
#endif

  auto publish_arm = [this](const ArmGroup & arm) {
      if (arm.indices.empty() || !arm.cmd_pub) {
        return;
      }
      baxter_core_msgs::msg::JointCommand cmd;
      cmd.mode = to_baxter_mode(arm.active_mode);
      cmd.names = arm.joint_names;
      cmd.command.reserve(arm.indices.size());
      for (const std::size_t idx : arm.indices) {
        if (arm.active_mode == ControlMode::kVelocity) {
          cmd.command.push_back(vel_cmd_[idx]);
        } else if (arm.active_mode == ControlMode::kEffort) {
          cmd.command.push_back(eff_cmd_[idx]);
        } else {
          cmd.command.push_back(pos_cmd_[idx]);
        }
      }
      arm.cmd_pub->publish(cmd);
    };

  publish_arm(left_arm_);
  publish_arm(right_arm_);
  return return_type::OK;
}

void BaxterSystemHardware::stop_bridge()
{
  active_.store(false);
  if (bridge_exec_) {
    bridge_exec_->cancel();
  }
  if (bridge_thread_.joinable()) {
    bridge_thread_.join();
  }
  joint_state_sub_.reset();
  left_arm_.cmd_pub.reset();
  right_arm_.cmd_pub.reset();
  left_arm_.collision_sub.reset();
  right_arm_.collision_sub.reset();
  bridge_exec_.reset();
  bridge_node_.reset();
}

}  // namespace baxter_ros2_control

PLUGINLIB_EXPORT_CLASS(
  baxter_ros2_control::BaxterSystemHardware, hardware_interface::SystemInterface)
