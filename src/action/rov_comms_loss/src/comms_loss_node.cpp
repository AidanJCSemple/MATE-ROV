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

// MATE 2027 Task 2.6 on the ROV: surface on our own when topside goes silent, then signal.
//
//   pilot/estop (Bool, topside heartbeat) --+                     +--> rov/estop (Bool) -> thruster_driver
//   /sensors/depth (Odometry, z)          --+--> comms_loss_node --+--> controls/wrench (only while surfacing)
//                                                                  +--> rov/signal_lights (Bool)
//                                                                  +--> rov/comms_state (String)
//
// The node sits on the thruster driver's e-stop line: thruster_driver's `pilot/estop` input is remapped to
// `rov/estop`, and this node forwards topside's heartbeat to it unchanged while the link is up. When topside falls
// silent it feeds the driver its own heartbeat only for as long as it is thrusting to the surface. So:
// - an explicit e-stop from topside always wins, before or after the link drops;
// - if this node dies, the driver hears nothing and holds every thruster at neutral, as before.

#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rov_comms_loss/comms_loss_logic.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace rov_comms_loss
{

class CommsLossNode : public rclcpp::Node
{
public:
  CommsLossNode()
  : Node("comms_loss_node")
  {
    CommsLossSettings s;
    s.link_timeout = declare_parameter("link_timeout_s", s.link_timeout);
    s.ascent_force = declare_parameter("ascent_force_n", s.ascent_force);
    s.surface_z = declare_parameter("surface_z", s.surface_z);
    s.resurface_margin = declare_parameter("resurface_margin", s.resurface_margin);
    s.depth_timeout = declare_parameter("depth_timeout_s", s.depth_timeout);
    s.max_ascent_time = declare_parameter("max_ascent_time_s", s.max_ascent_time);
    frame_id_ = declare_parameter<std::string>("frame_id", "base_link");
    logic_ = CommsLossLogic(s);

    const auto reliable = rclcpp::QoS(1).reliable();
    estop_pub_ = create_publisher<std_msgs::msg::Bool>("rov/estop", reliable);
    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("controls/wrench", rclcpp::QoS(1));
    lights_pub_ = create_publisher<std_msgs::msg::Bool>("rov/signal_lights", reliable);
    state_pub_ = create_publisher<std_msgs::msg::String>("rov/comms_state", reliable);

    topside_sub_ =
      create_subscription<std_msgs::msg::Bool>("pilot/estop", reliable, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        logic_.on_topside(now().seconds(), m->data);
        estop_pub_->publish(*m);  // pass topside's word straight through
      });
    depth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/sensors/depth", rclcpp::QoS(10), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        logic_.on_depth(now().seconds(), m->pose.pose.position.z);
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { tick(); });
  }

private:
  void tick()
  {
    const Command cmd = logic_.update(now().seconds());
    if (cmd.state != last_state_) {
      RCLCPP_INFO(get_logger(), "%s", CommsLossLogic::name(cmd.state).c_str());
      last_state_ = cmd.state;
      std_msgs::msg::String st;
      st.data = CommsLossLogic::name(cmd.state);
      state_pub_->publish(st);
    }
    if (cmd.heave) {
      std_msgs::msg::Bool run;
      run.data = false;
      estop_pub_->publish(run);
      geometry_msgs::msg::WrenchStamped w;
      w.header.stamp = now();
      w.header.frame_id = frame_id_;
      w.wrench.force.z = *cmd.heave;
      wrench_pub_->publish(w);
    }
    if (cmd.lights != lights_) {
      lights_ = cmd.lights;
      std_msgs::msg::Bool l;
      l.data = lights_;
      lights_pub_->publish(l);
    }
  }

  CommsLossLogic logic_;
  std::string frame_id_;
  State last_state_{State::kLinked};
  bool lights_{false};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lights_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr topside_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr depth_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rov_comms_loss

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_comms_loss::CommsLossNode>());
  rclcpp::shutdown();
  return 0;
}
