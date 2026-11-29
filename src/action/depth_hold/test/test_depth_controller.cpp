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

#include "depth_hold/depth_controller.hpp"

using Catch::Matchers::WithinAbs;
using depth_hold::DepthController;
using depth_hold::DepthGains;

namespace
{

/// A 1-D ROV: mass with added mass, linear + quadratic drag, and a constant net buoyancy (N, up).
struct Plant
{
  double z{-1.0};
  double w{0.0};
  double buoyancy{2.3};

  void step(double force, double dt)
  {
    const double mass = 11.5 + 5.0;
    const double drag = -5.18 * w - 36.99 * w * std::abs(w);
    w += (force + buoyancy + drag) / mass * dt;
    z += w * dt;
  }
};

}  // namespace

TEST_CASE("Hold keeps a positively buoyant ROV at its depth", "[depth_hold]")
{
  DepthController c;
  Plant p;
  double force = 0.0;
  for (int i = 0; i < 600; ++i) {  // 60 s at 10 Hz, plant at 100 Hz
    const double t = i * 0.1;
    force = c.update(t, p.z, 0.0, true);
    for (int k = 0; k < 10; ++k) {
      p.step(force, 0.01);
    }
  }
  REQUIRE(c.holding());
  REQUIRE_THAT(p.z, WithinAbs(-1.0, 0.02));
  // The integral has learned to cancel the buoyancy
  REQUIRE_THAT(force, WithinAbs(-p.buoyancy, 0.3));
}

TEST_CASE("The pilot's heave passes through and the target follows", "[depth_hold]")
{
  DepthController c;
  REQUIRE_THAT(c.update(0.0, -1.0, -20.0, true), WithinAbs(-20.0, 1e-12));
  REQUIRE_FALSE(c.holding());
  c.update(0.1, -1.5, -20.0, true);
  REQUIRE_THAT(c.target(), WithinAbs(-1.5, 1e-12));
  // Letting go holds where the ROV is now, with no jump: zero error there
  c.update(0.2, -1.5, 0.0, true);
  REQUIRE(c.holding());
  REQUIRE_THAT(c.target(), WithinAbs(-1.5, 1e-12));
}

TEST_CASE("Disabled, the controller only passes the pilot through", "[depth_hold]")
{
  DepthController c;
  REQUIRE_THAT(c.update(0.0, -2.0, 0.0, false), WithinAbs(0.0, 1e-12));
  REQUIRE_THAT(c.update(0.1, -2.5, 3.0, false), WithinAbs(3.0, 1e-12));
  REQUIRE_FALSE(c.holding());
}

TEST_CASE("The output is clamped and the integral doesn't wind up", "[depth_hold]")
{
  DepthGains g;
  g.max_force = 10.0;
  DepthController c(g);
  c.update(0.0, -1.0, 0.0, true);  // target -1 m
  double out = 0.0;
  for (int i = 1; i <= 100; ++i) {
    out = c.update(i * 0.1, -3.0, 0.0, true);  // stuck 2 m too deep
  }
  REQUIRE_THAT(out, WithinAbs(10.0, 1e-12));
  // Back at the target and settled, the integral didn't store up the 10 s of saturation
  for (int i = 1; i <= 50; ++i) {
    out = c.update(10.0 + i * 0.1, -1.0, 0.0, true);
  }
  REQUIRE(std::abs(out) < 1.0);
}
