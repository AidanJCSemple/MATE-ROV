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

#include <cmath>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "rov_hold/heading_controller.hpp"

using Catch::Matchers::WithinAbs;
using rov_hold::HeadingController;

namespace
{

/// A 1-D yawing ROV: inertia with added inertia, linear + quadratic drag, and a disturbance torque.
struct YawPlant
{
  double psi{0.0};
  double r{0.0};
  double disturbance{0.0};

  void step(double torque, double dt)
  {
    const double inertia = 0.21 + 0.1;
    const double drag = -0.07 * r - 1.55 * r * std::abs(r);
    r += (torque + disturbance + drag) / inertia * dt;
    psi += r * dt;
  }
};

}  // namespace

TEST_CASE("Hold keeps the heading against a steady disturbance", "[heading]")
{
  HeadingController c;
  YawPlant p;
  p.disturbance = 0.8;  // e.g. the tether pulling one side
  double torque = 0.0;
  for (int i = 0; i < 1500; ++i) {  // 30 s at 50 Hz, plant at 500 Hz
    torque = c.update(i * 0.02, p.r, 0.0, true);
    for (int k = 0; k < 10; ++k) {
      p.step(torque, 0.002);
    }
  }
  REQUIRE(c.holding());
  REQUIRE_THAT(HeadingController::wrap(p.psi), WithinAbs(0.0, 0.02));
  REQUIRE_THAT(torque, WithinAbs(-0.8, 0.1));  // the integral cancels the disturbance
}

TEST_CASE("The pilot turns freely and the new heading is held", "[heading]")
{
  HeadingController c;
  YawPlant p;
  double t = 0.0;
  for (int i = 0; i < 100; ++i, t += 0.02) {  // 2 s of pilot yaw
    const double torque = c.update(t, p.r, 3.0, true);
    REQUIRE_THAT(torque, WithinAbs(3.0, 1e-12));
    for (int k = 0; k < 10; ++k) {
      p.step(torque, 0.002);
    }
  }
  REQUIRE_FALSE(c.holding());
  for (int i = 0; i < 1000; ++i, t += 0.02) {  // let go
    const double torque = c.update(t, p.r, 0.0, true);
    for (int k = 0; k < 10; ++k) {
      p.step(torque, 0.002);
    }
  }
  REQUIRE(c.holding());
  // It holds where the pilot let go: the coasting overshoot is pulled back to the target
  REQUIRE_THAT(HeadingController::wrap(c.heading() - c.target()), WithinAbs(0.0, 0.02));
  REQUIRE_THAT(HeadingController::wrap(c.heading() - p.psi), WithinAbs(0.0, 0.05));
}

TEST_CASE("Heading error takes the short way round", "[heading]")
{
  REQUIRE_THAT(HeadingController::wrap(3.0 * M_PI / 2.0), WithinAbs(-M_PI / 2.0, 1e-12));
  REQUIRE_THAT(HeadingController::wrap(-3.0 * M_PI / 2.0), WithinAbs(M_PI / 2.0, 1e-12));
}
