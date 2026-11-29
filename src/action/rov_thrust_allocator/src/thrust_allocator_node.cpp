// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// ROS 2 thrust allocator node, from Kenley's allocation strategy, sections 4 and 5.
//
//   /rov/cmd_wrench (geometry_msgs/WrenchStamped, base_link)
//     -> ThrustAllocator
//     -> /rov/thruster_normalized (std_msgs/Float64MultiArray, [-1, 1], one per thruster)
//        /rov/thruster_pwm        (std_msgs/UInt16MultiArray, us, one per thruster)
//
// The thruster geometry and limits come from parameters (config/thrusters.yaml), as section 5
// asks, so a frame change needs no recompile. A watchdog zeroes the thrusters when commands stop.

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int16_multi_array.hpp>

#include "rov_thrust_allocator/thrust_allocator.hpp"

using std::chrono_literals::operator""ms;

class ThrustAllocatorNode : public rclcpp::Node
{
public:
  ThrustAllocatorNode()
  : Node("thrust_allocator_node")
  {
    auto names = declare_parameter<std::vector<std::string>>("thruster_names");
    std::vector<rov_control::ThrusterSpec> specs;
    for (const auto & name : names) {
      auto pos = declare_parameter<std::vector<double>>(name + ".position");
      auto dir = declare_parameter<std::vector<double>>(name + ".direction");
      if (pos.size() != 3 || dir.size() != 3) {
        throw std::invalid_argument(name + ": position and direction need 3 values each");
      }
      specs.push_back(
        {name,
         {pos[0], pos[1], pos[2]},
         {dir[0], dir[1], dir[2]},
         declare_parameter<double>(name + ".max_forward_thrust"),
         declare_parameter<double>(name + ".max_reverse_thrust"),
         declare_parameter<std::string>(name + ".group", "all")});
    }
    auto desat = declare_parameter<std::string>("desaturation", "global");
    if (desat != "global" && desat != "per_group") {
      throw std::invalid_argument("desaturation must be 'global' or 'per_group'");
    }
    watchdog_timeout_ = declare_parameter<double>("watchdog_timeout", 0.25);

    allocator_ = std::make_unique<rov_control::ThrustAllocator>(
      specs, desat == "per_group" ? rov_control::Desaturation::kPerGroup : rov_control::Desaturation::kGlobal);
    RCLCPP_INFO(
      get_logger(),
      "%zu thrusters, controllable DoFs: %d of 6, desaturation: %s",
      specs.size(),
      allocator_->rank(),
      desat.c_str());

    wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/rov/cmd_wrench", 10, std::bind(&ThrustAllocatorNode::onWrenchCommand, this, std::placeholders::_1));
    norm_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/rov/thruster_normalized", 10);
    pwm_pub_ = create_publisher<std_msgs::msg::UInt16MultiArray>("/rov/thruster_pwm", 10);

    // Failsafe watchdog timer (50 Hz)
    last_cmd_time_ = now();
    watchdog_timer_ = create_wall_timer(20ms, std::bind(&ThrustAllocatorNode::watchdogCallback, this));
  }

private:
  void onWrenchCommand(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
  {
    last_cmd_time_ = now();
    rov_control::Wrench6DoF wrench{
      msg->wrench.force.x,
      msg->wrench.force.y,
      msg->wrench.force.z,
      msg->wrench.torque.x,
      msg->wrench.torque.y,
      msg->wrench.torque.z};
    publishCommands(allocator_->compute(wrench));
  }

  void watchdogCallback()
  {
    // Neutralize all thrusters if no command was received for longer than the timeout
    if ((now() - last_cmd_time_).seconds() > watchdog_timeout_) {
      publishCommands(allocator_->compute(rov_control::Wrench6DoF{}));
    }
  }

  void publishCommands(const rov_control::ThrusterCommand & cmd)
  {
    std_msgs::msg::Float64MultiArray norm_msg;
    norm_msg.data = cmd.normalized_thrust;
    norm_pub_->publish(norm_msg);

    std_msgs::msg::UInt16MultiArray pwm_msg;
    pwm_msg.data = cmd.pwm_us;
    pwm_pub_->publish(pwm_msg);
  }

  std::unique_ptr<rov_control::ThrustAllocator> allocator_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr norm_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16MultiArray>::SharedPtr pwm_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Time last_cmd_time_;
  double watchdog_timeout_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ThrustAllocatorNode>());
  rclcpp::shutdown();
  return 0;
}
