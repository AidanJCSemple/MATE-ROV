# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""DockingLogic against a toy ROV whose camera is mounted at an unknown angle, mirrored."""

import math

import pytest
from rov_autonomy.docking import DockingLogic, DockingSettings


class ToyRov:
    """Overdamped: velocity follows force. The camera sees body motion rotated 30 deg and mirrored."""

    def __init__(self, x=0.15, y=-0.10, z=1.2, depth=-3.0, sink=-4.0):
        self.x, self.y, self.z, self.depth, self.sink = x, y, z, depth, sink
        a = math.radians(30)
        self.m = (
            (math.cos(a), math.sin(a)),
            (math.sin(a), -math.cos(a)),
        )  # rotation + mirror

    def step(self, force, dt):
        fx, fy, fz = force
        vb = (0.03 * fx, 0.03 * fy)
        (a, b), (c, d) = self.m
        self.x += (a * vb[0] + b * vb[1]) * dt
        self.y += (c * vb[0] + d * vb[1]) * dt
        vz = 0.03 * (fz + self.sink)  # the payload pulls down
        self.z += vz * dt
        self.depth += vz * dt


def run(logic, rov, seconds=120, dt=0.05, released_drop=True):
    t = 0.0
    logic.start(t)
    released_at = None
    while t < seconds and logic.active:
        t += dt
        logic.on_tag(t, rov.x, rov.y, rov.z)
        out = logic.step(t, rov.depth)
        if out.release and released_at is None:
            released_at = (rov.x, rov.y, rov.z)
            if released_drop:
                rov.z = 0.06  # the pipe drops into the port
        if released_at is None:
            rov.step(out.force, dt)
        # once let go, the tag moves with the payload, not the ROV: it stays where it dropped (or stuck)
    return released_at


def test_docks_with_an_unknown_mirrored_camera():
    logic = DockingLogic(DockingSettings())
    released = run(logic, ToyRov())
    assert logic.state == "DONE", logic.message
    x, y, z = released
    assert math.hypot(x, y) < DockingSettings().release_xy
    assert z == pytest.approx(
        DockingSettings().hover_height, abs=DockingSettings().release_z
    )


def test_fails_if_the_pipe_does_not_go_in():
    logic = DockingLogic(DockingSettings())
    run(logic, ToyRov(), released_drop=False)
    assert logic.state == "FAILED"
    assert "didn't go in" in logic.message


def test_fails_without_a_tag():
    logic = DockingLogic(DockingSettings(search_timeout=2.0))
    logic.start(0.0)
    t = 0.0
    while t < 10 and logic.active:
        t += 0.05
        logic.step(t, -3.5)  # already at depth, never a tag
    assert logic.state == "FAILED"
    assert "no tag" in logic.message


def test_abort():
    logic = DockingLogic()
    logic.start(0.0)
    logic.abort(1.0)
    assert not logic.active
    assert logic.step(1.1).force == (0.0, 0.0, 0.0)
