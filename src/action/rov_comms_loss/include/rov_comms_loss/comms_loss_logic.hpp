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

#pragma once

#include <optional>
#include <string>

namespace rov_comms_loss
{

/// Tuning for CommsLossLogic. Times in s, depth as z in m (surface 0, up positive), force in N.
struct CommsLossSettings
{
  double link_timeout{1.0};  // topside silent this long = communications lost
  double ascent_force{25.0};  // upward thrust while surfacing
  double surface_z{-0.15};  // at or above this the ROV has broken the surface
  double resurface_margin{0.25};  // sinking this far below surface_z after surfacing starts the climb again
  double depth_timeout{0.5};  // a depth reading older than this is unknown
  double max_ascent_time{60.0};  // stop thrusting after this long, whatever the depth says
};

enum class State
{
  kLinked,  // topside is talking: do nothing
  kEstopped,  // topside's last word was e-stop: never thrust on our own
  kAscending,  // comms lost: thrust up
  kSurfaced  // comms lost and at the surface: thrusters off, signal the station
};

/// What the node should do this tick.
struct Command
{
  State state{State::kLinked};
  std::optional<double> heave;  // when set, publish this upward force and keep the thrusters alive
  bool lights{false};  // the "back on the air" signal
};

/**
 * @brief MATE 2027 Task 2.6: notice that topside has gone silent, thrust to the surface, then signal.
 *
 * Runs on the ROV. Communications count as lost when no topside message (the pilot's e-stop heartbeat) has arrived
 * for link_timeout. An explicit e-stop always wins: if topside's last heartbeat said stop, the ROV never thrusts on
 * its own and simply floats up on its positive buoyancy. Once it breaks the surface it turns the thrusters off and the
 * signal lights on; if it then sinks back more than resurface_margin (a positively buoyant ROV won't, one carrying a
 * heavy payload will) it climbs again, lights still on. With no depth reading it thrusts for at most
 * max_ascent_time. Any topside message returns control at once.
 * No ROS in here, so it can be unit tested.
 */
class CommsLossLogic
{
public:
  explicit CommsLossLogic(const CommsLossSettings & settings = {});

  /// A topside heartbeat arrived at `t`; `estop` is its value.
  void on_topside(double t, bool estop);

  /// A depth reading (z, m) arrived at `t`.
  void on_depth(double t, double z);

  /// What to do at time `t`.
  Command update(double t);

  static std::string name(State s);

private:
  CommsLossSettings s_;
  std::optional<double> topside_t_;
  bool last_estop_{true};  // until topside says otherwise, assume stopped
  std::optional<double> depth_t_;
  double depth_z_{0.0};
  std::optional<double> lost_since_;
  bool surfaced_{false};
  bool signalled_{false};
};

}  // namespace rov_comms_loss
