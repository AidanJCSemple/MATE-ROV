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

// Depth hold and heading hold between the pilot and the thrust allocator.
//
//   pilot/wrench (WrenchStamped)             --+
//   /sensors/depth (Odometry, z)             --+
//   /sensors/camera_down/imu (Imu, yaw rate) --+--> hold_node --> controls/wrench (WrenchStamped)
//   pilot/depth_hold, pilot/heading_hold     --+               --> controls/depth_target (Float64, z in m)
//                                                              --> controls/heading (Float64, rad, integrated)
//                                                              --> controls/heading_target (Float64, rad)
//
// Surge and sway pass straight through. Heave is the pilot's while they command it, the DepthController's
// otherwise; yaw likewise with the HeadingController. A sensor that goes quiet hands its axis back to the pilot,
// so a dead sensor never leaves the ROV pushing on its own.

#include <chrono>
#include <memory>
#include <optional>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rov_hold/depth_controller.hpp"
#include "rov_hold/heading_controller.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"

namespace rov_hold
{

class HoldNode : public rclcpp::Node
{
public:
  using Clock = std::chrono::steady_clock;

  HoldNode()
  : Node("hold_node")
  {
    DepthGains d;
    d.kp = declare_parameter("depth.kp", d.kp);
    d.ki = declare_parameter("depth.ki", d.ki);
    d.kd = declare_parameter("depth.kd", d.kd);
    d.max_force = declare_parameter("depth.max_force", d.max_force);
    d.integral_limit = declare_parameter("depth.integral_limit", d.integral_limit);
    d.derivative_tau = declare_parameter("depth.derivative_tau", d.derivative_tau);
    d.pilot_deadband = declare_parameter("depth.pilot_deadband", d.pilot_deadband);
    depth_enabled_ = declare_parameter("depth.enabled", true);
    depth_ = DepthController(d);

    HeadingGains h;
    h.kp = declare_parameter("heading.kp", h.kp);
    h.ki = declare_parameter("heading.ki", h.ki);
    h.kd = declare_parameter("heading.kd", h.kd);
    h.max_torque = declare_parameter("heading.max_torque", h.max_torque);
    h.integral_limit = declare_parameter("heading.integral_limit", h.integral_limit);
    h.pilot_deadband = declare_parameter("heading.pilot_deadband", h.pilot_deadband);
    heading_enabled_ = declare_parameter("heading.enabled", true);
    heading_ = HeadingController(h);

    timeout_ = std::chrono::duration<double>(declare_parameter("sensor_timeout_s", 0.5));

    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("controls/wrench", rclcpp::QoS(1));
    depth_target_pub_ = create_publisher<std_msgs::msg::Float64>("controls/depth_target", rclcpp::QoS(1));
    heading_pub_ = create_publisher<std_msgs::msg::Float64>("controls/heading", rclcpp::QoS(1));
    heading_target_pub_ = create_publisher<std_msgs::msg::Float64>("controls/heading_target", rclcpp::QoS(1));

    pilot_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      "pilot/wrench", rclcpp::QoS(1), [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr m) { on_pilot(*m); });
    depth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/sensors/depth", rclcpp::QoS(10), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { on_depth(*m); });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/sensors/camera_down/imu", rclcpp::QoS(10), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_imu(*m); });
    depth_toggle_ = create_subscription<std_msgs::msg::Bool>(
      "pilot/depth_hold", rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        toggle("Depth", depth_enabled_, m->data);
      });
    heading_toggle_ = create_subscription<std_msgs::msg::Bool>(
      "pilot/heading_hold", rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        toggle("Heading", heading_enabled_, m->data);
      });

    RCLCPP_INFO(
      get_logger(), "Depth hold %s, heading hold %s", depth_enabled_ ? "on" : "off", heading_enabled_ ? "on" : "off");
  }

private:
  void toggle(const char * what, bool & flag, bool value)
  {
    if (value != flag) {
      RCLCPP_INFO(get_logger(), "%s hold %s", what, value ? "on" : "off");
    }
    flag = value;
  }

  bool fresh(const std::optional<Clock::time_point> & t) const
  {
    return t && Clock::now() - *t < timeout_;
  }

  static void publish(const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr & pub, double value)
  {
    std_msgs::msg::Float64 m;
    m.data = value;
    pub->publish(m);
  }

  void on_depth(const nav_msgs::msg::Odometry & m)
  {
    if (!fresh(depth_time_)) {
      depth_.reset();  // after a gap, start over from where the ROV is now
    }
    heave_ =
      depth_.update(rclcpp::Time(m.header.stamp).seconds(), m.pose.pose.position.z, pilot_.force.z, depth_enabled_);
    depth_time_ = Clock::now();
    if (depth_.holding()) {
      publish(depth_target_pub_, depth_.target());
    }
  }

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    yaw_ =
      heading_.update(rclcpp::Time(m.header.stamp).seconds(), m.angular_velocity.z, pilot_.torque.z, heading_enabled_);
    imu_time_ = Clock::now();
    publish(heading_pub_, heading_.heading());
    if (heading_.holding()) {
      publish(heading_target_pub_, heading_.target());
    }
  }

  void on_pilot(const geometry_msgs::msg::WrenchStamped & m)
  {
    pilot_ = m.wrench;
    auto out = m;
    if (depth_enabled_ && fresh(depth_time_) && depth_.holding()) {
      out.wrench.force.z = heave_;
    }
    if (heading_enabled_ && fresh(imu_time_) && heading_.holding()) {
      out.wrench.torque.z = yaw_;
    }
    if ((depth_enabled_ && !fresh(depth_time_)) || (heading_enabled_ && !fresh(imu_time_))) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "A hold's sensor is quiet: the pilot has that axis");
    }
    wrench_pub_->publish(out);
  }

  DepthController depth_;
  HeadingController heading_;
  bool depth_enabled_{true};
  bool heading_enabled_{true};
  std::chrono::duration<double> timeout_{0.5};
  geometry_msgs::msg::Wrench pilot_;
  double heave_{0.0};
  double yaw_{0.0};
  std::optional<Clock::time_point> depth_time_;
  std::optional<Clock::time_point> imu_time_;

  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr depth_target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_target_pub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr pilot_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr depth_toggle_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr heading_toggle_;
};

}  // namespace rov_hold

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_hold::HoldNode>());
  rclcpp::shutdown();
  return 0;
}
