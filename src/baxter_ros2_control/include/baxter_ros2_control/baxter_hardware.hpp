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

#ifndef BAXTER_ROS2_CONTROL__BAXTER_HARDWARE_HPP_
#define BAXTER_ROS2_CONTROL__BAXTER_HARDWARE_HPP_

#include <atomic>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "baxter_core_msgs/msg/collision_avoidance_state.hpp"
#include "baxter_core_msgs/msg/joint_command.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/version.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace baxter_ros2_control
{

enum class ControlMode
{
  kPosition,
  kVelocity,
  kEffort,
};

class BaxterSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(BaxterSystemHardware)

  ~BaxterSystemHardware() override;

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
#else
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
#endif

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct ArmGroup
  {
    std::string prefix;
    std::vector<std::size_t> indices;
    std::vector<std::string> joint_names;
    ControlMode active_mode = ControlMode::kPosition;
    ControlMode pending_mode = ControlMode::kPosition;
    rclcpp::Publisher<baxter_core_msgs::msg::JointCommand>::SharedPtr cmd_pub;
    rclcpp::Subscription<baxter_core_msgs::msg::CollisionAvoidanceState>::SharedPtr collision_sub;
    bool in_collision = false;
    std::string collision_summary;
  };

  void on_joint_states(const sensor_msgs::msg::JointState::ConstSharedPtr & msg);
  void on_collision_state(
    ArmGroup & arm, const char * side,
    const baxter_core_msgs::msg::CollisionAvoidanceState::ConstSharedPtr & msg);
  void stop_bridge();
  static bool parse_interface(
    const std::string & full_name, std::string & joint, ControlMode & mode);

  std::string joint_states_topic_{"/robot/joint_states"};
  std::string left_command_topic_{"/robot/limb/left/joint_command"};
  std::string right_command_topic_{"/robot/limb/right/joint_command"};

  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, std::size_t> joint_index_;
  ArmGroup left_arm_;
  ArmGroup right_arm_;

  std::mutex state_mutex_;
  std::vector<double> rx_pos_;
  std::vector<double> rx_vel_;
  std::vector<double> rx_eff_;
  bool rx_received_{false};

  std::vector<double> pos_state_;
  std::vector<double> vel_state_;
  std::vector<double> eff_state_;
  std::vector<double> pos_cmd_;
  std::vector<double> vel_cmd_;
  std::vector<double> eff_cmd_;

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  std::vector<hardware_interface::StateInterface::SharedPtr> pos_state_handles_;
  std::vector<hardware_interface::StateInterface::SharedPtr> vel_state_handles_;
  std::vector<hardware_interface::StateInterface::SharedPtr> eff_state_handles_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> pos_cmd_handles_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> vel_cmd_handles_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> eff_cmd_handles_;
#endif

  std::atomic<bool> active_{false};
  bool state_synced_{false};

  rclcpp::Node::SharedPtr bridge_node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> bridge_exec_;
  std::thread bridge_thread_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
};

}  // namespace baxter_ros2_control

#endif  // BAXTER_ROS2_CONTROL__BAXTER_HARDWARE_HPP_
