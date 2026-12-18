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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "baxter_core_msgs/msg/joint_command.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/lifecycle_state_names.hpp"
#include "hardware_interface/version.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace
{
constexpr char kTestUrdf[] =
  R"(
<?xml version="1.0"?>
<robot name="baxter_test">
  <link name="base"/>
  <link name="left_s0_link"/>
  <link name="right_s0_link"/>
  <joint name="left_s0" type="revolute">
    <parent link="base"/><child link="left_s0_link"/>
    <limit lower="-1.7" upper="1.7" effort="50.0" velocity="2.0"/>
  </joint>
  <joint name="right_s0" type="revolute">
    <parent link="base"/><child link="right_s0_link"/>
    <limit lower="-1.7" upper="1.7" effort="50.0" velocity="2.0"/>
  </joint>
  <ros2_control name="baxter_system" type="system">
    <hardware>
      <plugin>baxter_ros2_control/BaxterSystemHardware</plugin>
      <param name="joint_states_topic">/test/baxter/joint_states</param>
      <param name="left_command_topic">/test/baxter/left/joint_command</param>
      <param name="right_command_topic">/test/baxter/right/joint_command</param>
    </hardware>
    <joint name="left_s0">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <command_interface name="effort"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
    </joint>
    <joint name="right_s0">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <command_interface name="effort"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
    </joint>
  </ros2_control>
</robot>
)";
}  // namespace

class BaxterHardwareTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(BaxterHardwareTest, ResourceManagerLoadsBridgesAndGuardsZeroJump)
{
  auto test_node = std::make_shared<rclcpp::Node>("test_baxter_hw_driver");
  auto js_pub = test_node->create_publisher<sensor_msgs::msg::JointState>(
    "/test/baxter/joint_states", 10);

  std::vector<baxter_core_msgs::msg::JointCommand> left_cmds;
  std::vector<baxter_core_msgs::msg::JointCommand> right_cmds;
  auto left_sub = test_node->create_subscription<baxter_core_msgs::msg::JointCommand>(
    "/test/baxter/left/joint_command", 10,
    [&](const baxter_core_msgs::msg::JointCommand::ConstSharedPtr & msg) {
      left_cmds.push_back(*msg);
    });
  auto right_sub = test_node->create_subscription<baxter_core_msgs::msg::JointCommand>(
    "/test/baxter/right/joint_command", 10,
    [&](const baxter_core_msgs::msg::JointCommand::ConstSharedPtr & msg) {
      right_cmds.push_back(*msg);
    });

  auto rm = std::make_unique<hardware_interface::ResourceManager>(
    kTestUrdf, test_node->get_clock(), test_node->get_logger(), false);
  ASSERT_EQ(rm->system_components_size(), 1u);

  rclcpp_lifecycle::State active_state(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    hardware_interface::lifecycle_state_names::ACTIVE);
  ASSERT_EQ(
    rm->set_component_state("baxter_system", active_state), hardware_interface::return_type::OK);

  const rclcpp::Time now(0, 0, RCL_STEADY_TIME);
  const rclcpp::Duration period(0, 10000000);

  // Before /robot/joint_states is received, write() must NOT publish any command.
  rm->read(now, period);
  rm->write(now, period);
  rclcpp::spin_some(test_node);
  EXPECT_TRUE(left_cmds.empty());
  EXPECT_TRUE(right_cmds.empty());

  auto read_val = [](auto & loaned) -> double {
#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
      return loaned.get_optional().value_or(0.0);
#else
      return loaned.get_value();
#endif
    };

  // Publish initial robot joint state and allow bridge subscription to receive it.
  sensor_msgs::msg::JointState js;
  js.name = {"left_s0", "right_s0"};
  js.position = {0.42, -0.35};
  js.velocity = {0.1, -0.2};
  js.effort = {1.5, -2.5};

  for (int i = 0; i < 30; ++i) {
    js_pub->publish(js);
    rm->read(now, period);
    auto loaned_pos = rm->claim_state_interface("left_s0/position");
    if (std::abs(read_val(loaned_pos) - 0.42) < 1e-6) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  {
    auto left_pos = rm->claim_state_interface("left_s0/position");
    auto right_eff = rm->claim_state_interface("right_s0/effort");
    EXPECT_NEAR(read_val(left_pos), 0.42, 1e-6);
    EXPECT_NEAR(read_val(right_eff), -2.5, 1e-6);
  }

  // First write after sync holds current measured positions instead of snapping to 0.
  rm->write(now, period);
  for (int i = 0; i < 20 && (left_cmds.empty() || right_cmds.empty()); ++i) {
    rclcpp::spin_some(test_node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_FALSE(left_cmds.empty());
  ASSERT_FALSE(right_cmds.empty());
  EXPECT_EQ(left_cmds.back().mode, baxter_core_msgs::msg::JointCommand::POSITION_MODE);
  EXPECT_NEAR(left_cmds.back().command.at(0), 0.42, 1e-6);
  EXPECT_NEAR(right_cmds.back().command.at(0), -0.35, 1e-6);

  // Switch to effort mode and verify TORQUE_MODE command emission.
  ASSERT_TRUE(rm->prepare_command_mode_switch({"left_s0/effort"}, {"left_s0/position"}));
  ASSERT_TRUE(rm->perform_command_mode_switch({"left_s0/effort"}, {"left_s0/position"}));
  {
    auto left_eff_cmd = rm->claim_command_interface("left_s0/effort");
    ASSERT_TRUE(left_eff_cmd.set_value(3.25));
  }
  const std::size_t prev_count = left_cmds.size();
  rm->write(now, period);
  for (int i = 0; i < 20 && left_cmds.size() == prev_count; ++i) {
    rclcpp::spin_some(test_node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(left_cmds.size(), prev_count);
  EXPECT_EQ(left_cmds.back().mode, baxter_core_msgs::msg::JointCommand::TORQUE_MODE);
  EXPECT_NEAR(left_cmds.back().command.at(0), 3.25, 1e-6);
}
