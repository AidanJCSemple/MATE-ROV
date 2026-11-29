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

#include "rov_comms_loss/comms_loss_logic.hpp"

#include <string>

namespace rov_comms_loss
{

CommsLossLogic::CommsLossLogic(const CommsLossSettings & settings)
: s_(settings)
{}

void CommsLossLogic::on_topside(double t, bool estop)
{
  topside_t_ = t;
  last_estop_ = estop;
  lost_since_.reset();
  surfaced_ = false;
  signalled_ = false;
}

void CommsLossLogic::on_depth(double t, double z)
{
  depth_t_ = t;
  depth_z_ = z;
}

Command CommsLossLogic::update(double t)
{
  Command cmd;
  // Never heard from topside, or heard recently: not our business
  if (!topside_t_ || t - *topside_t_ < s_.link_timeout) {
    cmd.state = State::kLinked;
    return cmd;
  }
  if (last_estop_) {
    cmd.state = State::kEstopped;
    return cmd;
  }
  if (!lost_since_) {
    lost_since_ = t;
  }
  const bool depth_known = depth_t_ && t - *depth_t_ < s_.depth_timeout;
  if (depth_known && depth_z_ >= s_.surface_z) {
    surfaced_ = true;
    signalled_ = true;  // the lights stay on from the first time it breaks the surface
  } else if (depth_known && depth_z_ < s_.surface_z - s_.resurface_margin) {
    surfaced_ = false;  // sinking again (e.g. carrying a heavy payload): climb back up
  }
  cmd.lights = signalled_;
  if (surfaced_ || t - *lost_since_ > s_.max_ascent_time) {
    cmd.state = State::kSurfaced;
    return cmd;
  }
  cmd.state = State::kAscending;
  cmd.heave = s_.ascent_force;
  return cmd;
}

std::string CommsLossLogic::name(State s)
{
  switch (s) {
    case State::kLinked:
      return "linked";
    case State::kEstopped:
      return "comms lost after an e-stop: thrusters stay off";
    case State::kAscending:
      return "comms lost: surfacing";
    case State::kSurfaced:
      return "comms lost: surfaced, signalling the station";
  }
  return "unknown";
}

}  // namespace rov_comms_loss
