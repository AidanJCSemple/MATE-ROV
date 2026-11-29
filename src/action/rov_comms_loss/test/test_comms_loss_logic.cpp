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

#include <catch2/catch_test_macros.hpp>

#include "rov_comms_loss/comms_loss_logic.hpp"

using rov_comms_loss::CommsLossLogic;
using rov_comms_loss::State;

TEST_CASE("Nothing happens while topside is talking", "[comms_loss]")
{
  CommsLossLogic l;
  REQUIRE(l.update(0.0).state == State::kLinked);  // never heard from topside
  l.on_topside(1.0, false);
  l.on_depth(1.0, -4.0);
  const auto cmd = l.update(1.5);
  REQUIRE(cmd.state == State::kLinked);
  REQUIRE_FALSE(cmd.heave);
}

TEST_CASE("Silence: thrust up, stop at the surface, then signal", "[comms_loss]")
{
  CommsLossLogic l;
  l.on_topside(0.0, false);
  l.on_depth(0.0, -4.0);
  REQUIRE(l.update(0.5).state == State::kLinked);
  l.on_depth(1.2, -4.0);
  auto cmd = l.update(1.2);
  REQUIRE(cmd.state == State::kAscending);
  REQUIRE(cmd.heave);
  REQUIRE(*cmd.heave > 0.0);
  REQUIRE_FALSE(cmd.lights);
  l.on_depth(10.0, -0.1);
  cmd = l.update(10.0);
  REQUIRE(cmd.state == State::kSurfaced);
  REQUIRE_FALSE(cmd.heave);
  REQUIRE(cmd.lights);
  // Bobbing back under a little doesn't restart the climb
  l.on_depth(11.0, -0.3);
  REQUIRE(l.update(11.0).state == State::kSurfaced);
}

TEST_CASE("Sinking back after surfacing climbs again, lights still on", "[comms_loss]")
{
  CommsLossLogic l;
  l.on_topside(0.0, false);
  l.on_depth(5.0, -0.1);
  REQUIRE(l.update(5.0).state == State::kSurfaced);
  l.on_depth(9.0, -0.6);  // a heavy payload dragging it down
  const auto cmd = l.update(9.0);
  REQUIRE(cmd.state == State::kAscending);
  REQUIRE(cmd.heave);
  REQUIRE(cmd.lights);
}

TEST_CASE("An e-stop before the silence is never overridden", "[comms_loss]")
{
  CommsLossLogic l;
  l.on_topside(0.0, true);
  l.on_depth(5.0, -4.0);
  const auto cmd = l.update(5.0);
  REQUIRE(cmd.state == State::kEstopped);
  REQUIRE_FALSE(cmd.heave);
}

TEST_CASE("Topside coming back takes control at once", "[comms_loss]")
{
  CommsLossLogic l;
  l.on_topside(0.0, false);
  l.on_depth(2.0, -4.0);
  REQUIRE(l.update(2.0).state == State::kAscending);
  l.on_topside(2.1, false);
  REQUIRE(l.update(2.2).state == State::kLinked);
}

TEST_CASE("Unknown depth: climb for a bounded time, then stop", "[comms_loss]")
{
  CommsLossLogic l;
  l.on_topside(0.0, false);
  REQUIRE(l.update(2.0).state == State::kAscending);  // no depth reading at all
  const auto cmd = l.update(70.0);
  REQUIRE(cmd.state == State::kSurfaced);
  REQUIRE_FALSE(cmd.heave);
  REQUIRE_FALSE(cmd.lights);  // not known to be at the surface, so no "back on the air"
}
