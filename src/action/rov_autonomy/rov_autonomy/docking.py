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
"""Autonomous cargo docking (MATE 2027 Task 2.4, 20 points), steered by the docking bay's camera.

STATUS: EXPERIMENTAL, does not dock end to end in the sim yet. What works: the tag is detected by
apriltag_ros through the bay's port (within ~4 cm of the truth at 0.85 m), and the sequence below
docks a toy ROV in the unit tests. What doesn't: in the sim, the hanging payload swings during the
calibration pushes and carries the tag out of the camera's narrow view (+-9 degrees through the
4-inch port), so the tag is lost. Next steps to try: damp the swing (slower, smaller pushes, wait
longer), estimate the image-to-body map from the tag's own orientation instead of pushes, or track
the orange bucket in the bay camera from higher up to stay centred while descending.

The bay's camera sits inside the port looking up; the AprilTag is on the end of the payload's pipe,
facing down at it. So the tag's position in the camera frame IS the pipe's position relative to the
port: centre the tag, lower it, let go. No pool map and no ROV position estimate are needed.

What the camera can't tell us is how its image axes line up with the ROV's surge and sway. Rather than
assume a mounting, the program measures it: two short pushes (surge, then sway) and the way the tag
moves in the image give the 2 x 2 map from body motion to image motion. Heading hold keeps it valid.

The sequence, run by DockingLogic.step() at the control rate:
  DESCEND    dive (on the Bar30 depth) to search_z, where a pre-positioned ROV puts the tag in view
             (the camera looks out through the port, a narrow cone: the pilot parks the ROV with
             the payload within ~20 cm of straight over the bay before pressing start)
  SEARCH     hold there until the tag is seen steadily (gives up after search_timeout)
  CALIBRATE  push surge, then sway, and record how the tag moves
  ALIGN      centre the tag over the port and lower it to hover_height above the camera
  RELEASE    once centred and steady for settle_time: open the gripper
  CONFIRM    the tag should drop into the port (its height falls); then back off upwards
  DONE / FAILED

Plain Python with no ROS imports, so it can be unit tested.
"""

import math
from dataclasses import dataclass, field


@dataclass
class DockingSettings:
    search_z: float = -3.4  # base_link depth (m) to dive to: puts a held payload's tag ~0.85 m over the camera
    descend_force: float = (
        8.0  # N, diving to search_z: gently, a hard dive tilts and drifts the ROV
    )
    search_timeout: float = 20.0  # s at search_z without a steady tag before giving up
    seen_for: float = 1.0  # s of continuous detections that count as "found"
    tag_timeout: float = (
        1.0  # s without a detection that count as "not seen" (a small tag drops frames)
    )
    lost_timeout: float = (
        4.0  # s without a detection, once docking has begun, before giving up
    )
    # The camera sees out through the 4-inch port only: a cone of about +-9 degrees, so at 0.85 m the
    # tag must stay within ~0.14 m of the axis. The calibration pushes are kept small for that.
    probe_force: float = 3.0  # N for each calibration push
    probe_time: float = 0.7  # s per push
    steady_speed: float = 0.015  # m/s: the tag counts as still below this
    steady_time: float = 0.5  # s it must stay still before a position is recorded
    settle_max: float = 8.0  # s to wait for stillness before recording anyway
    min_probe_move: float = (
        0.01  # m the tag must move per push, or the calibration failed
    )
    kp_xy: float = 15.0  # N per m of tag offset
    ki_xy: float = 0.75  # N per m*s
    kd_xy: float = 40.0  # N per m/s of tag motion
    max_xy: float = 6.0  # N; gentle, so the hanging payload doesn't swing
    kp_z: float = 50.0  # N per m of height error
    ki_z: float = 8.0  # learns the payload's weight
    kd_z: float = 40.0  # N per m/s
    max_z: float = 20.0
    lower_rate: float = 0.08  # m/s the height target comes down while centred
    centred: float = 0.03  # m: lowering only while the tag is this close to the axis
    hover_height: float = (
        0.37  # m of tag above the camera at release: rim (0.31) + 6 cm
    )
    release_xy: float = (
        0.007  # m off-axis allowed at release (the pipe has ~2 cm clearance)
    )
    release_z: float = 0.03  # m from hover_height allowed at release
    settle_time: float = 1.0  # s centred and steady before letting go
    inserted_height: float = (
        0.25  # m: a tag below this after release means the pipe is in the port
    )
    confirm_time: float = 5.0  # s to wait for the drop
    backoff_force: float = 15.0  # N up after release
    backoff_time: float = 4.0  # s


@dataclass
class Output:
    """What to send this tick: a body-frame force (N) and whether the gripper should be open."""

    state: str
    force: tuple = (0.0, 0.0, 0.0)
    release: bool = False
    message: str = ""


@dataclass
class _Tag:
    t: float
    x: float
    y: float
    z: float


@dataclass
class DockingLogic:
    s: DockingSettings = field(default_factory=DockingSettings)

    def __post_init__(self):
        self.state = "IDLE"
        self.message = ""
        self._t0 = 0.0
        self._tag = None
        self._tag_prev = None
        self._vel = (0.0, 0.0, 0.0)
        self._seen_since = None
        self._probe = []  # tag positions recorded around each calibration push
        self._phase, self._phase_t, self._still_since = None, 0.0, None
        self._ux = self._uy = None  # image motion per unit body surge / sway
        self._ix = self._iy = self._iz = 0.0
        self._z_target = None
        self._steady_since = None
        self._last_t = None

    # ------------------------------------------------------------------ inputs

    def start(self, t):
        self.__post_init__()
        self._go("DESCEND", t, "diving to the search depth")

    def abort(self, t, why="aborted by the pilot"):
        self._go("FAILED", t, why)

    def on_tag(self, t, x, y, z):
        """A tag detection: its position in the docking camera's frame (m; z = height above the camera)."""
        tag = _Tag(t, x, y, z)
        if self._tag and t > self._tag.t:
            dt = t - self._tag.t
            raw = (
                (x - self._tag.x) / dt,
                (y - self._tag.y) / dt,
                (z - self._tag.z) / dt,
            )
            a = min(1.0, dt / 0.3)  # low-pass: detections jitter by a few mm
            self._vel = tuple(
                self._vel[i] + a * (raw[i] - self._vel[i]) for i in range(3)
            )
        if self._tag is None or t - self._tag.t > self.s.tag_timeout:
            self._seen_since = t
            self._vel = (0.0, 0.0, 0.0)
        self._tag = tag

    # ------------------------------------------------------------------ helpers

    @property
    def active(self):
        return self.state not in ("IDLE", "DONE", "FAILED")

    def _go(self, state, t, message):
        self.state, self._t0, self.message = state, t, message

    def _tag_fresh(self, t):
        return self._tag is not None and t - self._tag.t < self.s.tag_timeout

    def _body_from_image(self, ex, ey):
        """Body-frame (surge, sway) displacement that moves the tag by (ex, ey) in the image."""
        (a, c), (b, d) = (
            self._ux,
            self._uy,
        )  # columns: image motion per unit surge, per unit sway
        det = a * d - b * c
        return ((d * ex - b * ey) / det, (-c * ex + a * ey) / det)

    @staticmethod
    def _clamp(v, m):
        return max(-m, min(m, v))

    # ------------------------------------------------------------------ the sequence

    def step(self, t, depth_z=None):
        """One control tick. depth_z: the Bar30's z (m), for the dive before the tag is in view."""
        s = self.s
        dt = 0.0 if self._last_t is None else max(0.0, t - self._last_t)
        self._last_t = t
        st, el = self.state, t - self._t0
        if not self.active:
            return Output(st, message=self.message)

        if st == "DESCEND":
            if self._tag_fresh(t) and t - self._seen_since > s.seen_for:
                self._start_calibration(t)
                return Output(self.state, message=self.message)
            if depth_z is not None and depth_z <= s.search_z:
                self._go("SEARCH", t, "at the search depth, looking for the tag")
            return Output(st, force=(0.0, 0.0, -s.descend_force), message=self.message)

        if st == "SEARCH":
            if self._tag_fresh(t) and t - self._seen_since > s.seen_for:
                self._start_calibration(t)
            elif el > s.search_timeout:
                self._go(
                    "FAILED",
                    t,
                    "no tag in view: put the ROV over the docking bay and try again",
                )
            # hold the depth: a small push against the drift, the hold node isn't steering heave now
            fz = (
                0.0
                if depth_z is None
                else self._clamp(40.0 * (s.search_z - depth_z), 10.0)
            )
            return Output(self.state, force=(0.0, 0.0, fz), message=self.message)

        if st == "BACKOFF":  # the payload is in the port: the tag no longer matters
            if el > s.backoff_time:
                self._go(
                    "DONE", t, "docked: the payload is in the port, pilot has control"
                )
                return Output(self.state, release=True, message=self.message)
            return Output(
                st,
                force=(0.0, 0.0, s.backoff_force),
                release=True,
                message=self.message,
            )

        tag = self._tag
        if not self._tag_fresh(t):
            if tag is None or t - tag.t > s.lost_timeout:
                self._go("FAILED", t, "lost the tag")
                return Output(self.state, message=self.message)
            # a short dropout: stop moving sideways, keep the height, wait for the tag
            if st == "CONFIRM":
                return Output(st, release=True, message=self.message)
            # the stale reading says nothing new: keep the learned hover force, don't integrate on it
            return Output(
                st,
                force=(0.0, 0.0, self._clamp(self._iz, s.max_z)),
                message=self.message,
            )

        if st == "CALIBRATE":
            # settle, record; push surge, settle, record; push sway, settle, record. Settling
            # waits for the tag to stop moving, so the swing and the drift don't spoil the pushes.
            fz = self._hold_height(tag, dt, self._z_target)
            hold = Output(st, force=(0.0, 0.0, fz), message=self.message)
            pel = t - self._phase_t
            if self._phase in ("push_x", "push_y"):
                if pel < s.probe_time:
                    f = (
                        (s.probe_force, 0.0)
                        if self._phase == "push_x"
                        else (0.0, s.probe_force)
                    )
                    return Output(st, force=(f[0], f[1], fz), message=self.message)
                self._next_phase(t)
                return hold
            # a settle phase
            still = (
                math.hypot(self._vel[0], self._vel[1]) < s.steady_speed
                and abs(self._vel[2]) < s.steady_speed
            )
            self._still_since = (self._still_since or t) if still else None
            if (
                not (still and t - self._still_since >= s.steady_time)
                and pel < s.settle_max
            ):
                return hold
            self._probe.append((tag.x, tag.y))
            if len(self._probe) < 3:
                self._next_phase(t)
                return hold
            # all three positions recorded
            (x0, y0), (x1, y1), (x2, y2) = self._probe
            ux, uy = (x1 - x0, y1 - y0), (x2 - x1, y2 - y1)
            if math.hypot(*ux) < s.min_probe_move or math.hypot(*uy) < s.min_probe_move:
                self._go(
                    "FAILED",
                    t,
                    "the tag barely moved when pushed: is the payload held?",
                )
                return Output(self.state, message=self.message)
            nx, ny = math.hypot(*ux), math.hypot(*uy)
            self._ux, self._uy = (ux[0] / nx, ux[1] / nx), (uy[0] / ny, uy[1] / ny)
            if abs(self._ux[0] * self._uy[1] - self._ux[1] * self._uy[0]) < 0.5:
                self._go(
                    "FAILED",
                    t,
                    "surge and sway moved the tag the same way: calibration unclear",
                )
                return Output(self.state, message=self.message)
            self._go("ALIGN", t, "centring the pipe over the port and lowering it")
            return Output(self.state, force=(0.0, 0.0, fz), message=self.message)

        if st in ("ALIGN", "RELEASE"):
            off = math.hypot(tag.x, tag.y)
            if off < s.centred and self._z_target > s.hover_height:
                self._z_target = max(s.hover_height, self._z_target - s.lower_rate * dt)
            fx, fy = self._centre(tag, dt)
            fz = self._hold_height(tag, dt, self._z_target)
            ready = (
                self._z_target <= s.hover_height
                and off < s.release_xy
                and abs(tag.z - s.hover_height) < s.release_z
            )
            self._steady_since = (self._steady_since or t) if ready else None
            if ready and t - self._steady_since >= s.settle_time:
                self._go(
                    "CONFIRM", t, "released: waiting for the pipe to drop into the port"
                )
                return Output(self.state, release=True, message=self.message)
            return Output(st, force=(fx, fy, fz), message=self.message)

        if st == "CONFIRM":
            if tag.z < s.inserted_height:
                self._go("BACKOFF", t, "the pipe is in the port: backing off")
            elif el > s.confirm_time:
                self._go("FAILED", t, "released, but the pipe didn't go in")
            return Output(self.state, release=True, message=self.message)

        return Output(st, message=self.message)

    _PHASES = ("settle0", "push_x", "settle1", "push_y", "settle2")

    def _start_calibration(self, t):
        self._go("CALIBRATE", t, "tag found: measuring how the image moves")
        self._probe = []
        self._phase, self._phase_t, self._still_since = "settle0", t, None
        self._z_target = self._tag.z  # hold this height while probing

    def _next_phase(self, t):
        self._phase = self._PHASES[self._PHASES.index(self._phase) + 1]
        self._phase_t, self._still_since = t, None

    def _centre(self, tag, dt):
        s = self.s
        bx, by = self._body_from_image(
            -tag.x, -tag.y
        )  # move the tag to the image centre
        vx, vy = self._body_from_image(self._vel[0], self._vel[1])
        self._ix = self._clamp(self._ix + s.ki_xy * bx * dt, 2.0)
        self._iy = self._clamp(self._iy + s.ki_xy * by * dt, 2.0)
        fx = self._clamp(s.kp_xy * bx + self._ix - s.kd_xy * vx, s.max_xy)
        fy = self._clamp(s.kp_xy * by + self._iy - s.kd_xy * vy, s.max_xy)
        return fx, fy

    def _hold_height(self, tag, dt, target):
        """Heave force holding the tag at `target` m above the camera."""
        s = self.s
        err = target - tag.z  # positive: too low, push up
        self._iz = self._clamp(self._iz + s.ki_z * err * dt, 15.0)
        return self._clamp(s.kp_z * err + self._iz - s.kd_z * self._vel[2], s.max_z)
