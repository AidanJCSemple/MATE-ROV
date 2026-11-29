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

// Depth hold between the pilot and the thrust allocator.
//
//   pilot/wrench (WrenchStamped) --+
//   /sensors/depth (Odometry, z) --+--> depth_hold_node --> controls/wrench (WrenchStamped)
//   pilot/depth_hold (Bool)    ----+                    --> controls/depth_target (Float64, z in m)
//
// Everything but heave passes straight through. Heave is the pilot's while they command it, and the
// DepthController's otherwise. If the depth sensor goes quiet, the node falls back to passing the
// pilot through, so a dead sensor never leaves the ROV pushing on its own.

#include <chrono>
#include <memory>
#include <optional>

#include "depth_hold/depth_controller.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"

namespace depth_hold
{

class DepthHoldNode : public rclcpp::Node
{
public:
  using Clock = std::chrono::steady_clock;

  DepthHoldNode()
  : Node("depth_hold_node")
  {
    DepthGains g;
    g.kp = declare_parameter("kp", g.kp);
    g.ki = declare_parameter("ki", g.ki);
    g.kd = declare_parameter("kd", g.kd);
    g.max_force = declare_parameter("max_force", g.max_force);
    g.integral_limit = declare_parameter("integral_limit", g.integral_limit);
    g.derivative_tau = declare_parameter("derivative_tau", g.derivative_tau);
    g.pilot_deadband = declare_parameter("pilot_deadband", g.pilot_deadband);
    enabled_ = declare_parameter("enabled", true);
    depth_timeout_ = std::chrono::duration<double>(declare_parameter("depth_timeout_s", 0.5));
    controller_ = DepthController(g);

    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("controls/wrench", rclcpp::QoS(1));
    target_pub_ = create_publisher<std_msgs::msg::Float64>("controls/depth_target", rclcpp::QoS(1));
    pilot_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      "pilot/wrench", rclcpp::QoS(1), [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr msg) {
        on_pilot(*msg);
      });
    depth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/sensors/depth", rclcpp::QoS(10), [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { on_depth(*msg); });
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
      "pilot/depth_hold", rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data != enabled_) {
          RCLCPP_INFO(get_logger(), "Depth hold %s", msg->data ? "on" : "off");
        }
        enabled_ = msg->data;
      });
    RCLCPP_INFO(get_logger(), "Depth hold %s (kp %.1f, ki %.1f, kd %.1f)", enabled_ ? "on" : "off", g.kp, g.ki, g.kd);
  }

private:
  bool depth_fresh() const
  {
    return depth_time_ && Clock::now() - *depth_time_ < depth_timeout_;
  }

  void on_depth(const nav_msgs::msg::Odometry & msg)
  {
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    heave_ = controller_.update(t, msg.pose.pose.position.z, pilot_heave_, enabled_);
    depth_time_ = Clock::now();
    if (controller_.holding()) {
      std_msgs::msg::Float64 target;
      target.data = controller_.target();
      target_pub_->publish(target);
    }
  }

  void on_pilot(const geometry_msgs::msg::WrenchStamped & msg)
  {
    pilot_heave_ = msg.wrench.force.z;
    auto out = msg;
    if (enabled_ && depth_fresh() && controller_.holding()) {
      out.wrench.force.z = heave_;
    } else if (!depth_fresh() && controller_.has_target()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No depth readings: passing the pilot's heave through");
      controller_.reset();
    }
    wrench_pub_->publish(out);
  }

  DepthController controller_;
  bool enabled_{true};
  std::chrono::duration<double> depth_timeout_{0.5};
  double pilot_heave_{0.0};
  double heave_{0.0};
  std::optional<Clock::time_point> depth_time_;

  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_pub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr pilot_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr depth_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
};

}  // namespace depth_hold

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<depth_hold::DepthHoldNode>());
  rclcpp::shutdown();
  return 0;
}
