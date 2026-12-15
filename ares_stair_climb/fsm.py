"""Pure (ROS-free) state machine for the upper-platform (L2) climb.

Mission: after the red ramp the robot stops on the yellow transfer platform
(``transfer_red``, 0.6 m) facing west.  The controller then

  1. drives east through the wall gap onto the L1 platform (0.6 m),
  2. drives north to the L2 approach lane,
  3. rotates to yaw +pi/2 (facing north, right side east),
  4. strafes east until the right BT08M beams see the L2 west face,
  5. extends all four legs to lift the chassis,
  6. retracts the right legs (joint1 + joint4) while creeping east, so the
     right wheels rise to the L2 plane (0.9 m),
  7. continues east until the left photogate is over the L2 edge,
  8. retracts the left legs (joint2 + joint3), then moves the final margin so
     the left wheels land on L2.

The six-step core (lift, right legs, cross, left legs, final) is the same
motion used for the lower stair; only the approach pose and the step height
change.  The L2 platform is 3 x 3 m, so the left photogate (not the chassis
centre) can be used as the "cross" criterion: the robot may move deep onto
the platform before lifting the left wheels.

Legs are ``joint1..4`` in the order ``[front-right, front-left, rear-left,
rear-right]`` (see the BR ``CAD_TO_SIM`` mapping).  The lift is a vertical
prismatic joint with range ``[0, 0.36] m``; higher qpos = chassis higher.

Sensor conventions (matching ares_sim2027_mujoco):
  * BT08M ``/ares/br/bt08m/distance`` -> 8 floats, -1 = no hit.
    Indices 6, 7 (1-based 7, 8) face the robot's right side.
  * Photogate ``/ares/br/photogate`` -> 4 ints ordered [front, left, rear,
    right]; 1 = no ground within 0.17375 m below, 0 = surface present.  After
    the chassis is lifted, 0 means "over the upper platform" and 1 means
    "over the lower platform / gap".
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

# States.
ENTRY_EAST = "ENTRY_EAST"          # drive world +x through the wall gap onto L1
ENTRY_NORTH = "ENTRY_NORTH"        # drive world +y to the L2 approach lane
ALIGN = "ALIGN"                    # rotate in place to approach_yaw
APPROACH = "APPROACH"              # strafe until the right BT08M sees the face
LIFT = "LIFT"                      # extend all legs to lift the chassis
RIGHT = "RIGHT"                    # retract right legs -> wheels at L2 plane
CROSS = "CROSS"                    # strafe until the left side is over L2
LEFT = "LEFT"                      # retract left legs -> wheels at L2 plane
FINAL = "FINAL"                    # final strafe so the left wheels land on L2
DONE = "DONE"
ABORT = "ABORT"

# Leg qpos indices (0-based) for the [joint1, joint2, joint3, joint4] layout.
RIGHT_LEGS = (0, 3)  # joint1 (front-right), joint4 (rear-right)
LEFT_LEGS = (1, 2)   # joint2 (front-left), joint3 (rear-left)

# Sensor indices.
BT08M_RIGHT = (6, 7)   # 0-based indices of the right-facing beams
PHOTOGATE_LEFT = 1     # left side (y=0.5005), the trailing side of the approach


def wrap_angle(a: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def ramp_towards(current: list, target: list, max_delta: float) -> list:
    """Move each element of ``current`` toward ``target`` by at most
    ``max_delta``. Used to rate-limit leg commands so the stiff position
    servos (kp=5000) do not slam the chassis when a target changes."""
    out = []
    for c, t in zip(current, target):
        err = t - c
        if abs(err) <= max_delta:
            out.append(t)
        else:
            out.append(c + max_delta if err > 0 else c - max_delta)
    return out


@dataclass
class FsmParams:
    """Tunable parameters.

    ``config/stair_climb.yaml`` is the single source of truth for operation;
    these defaults are fallbacks for direct runs and unit tests and must
    match the YAML (``test_fsm.py::test_params_match_yaml`` enforces this).
    """
    # Entry from the yellow transfer (robot stopped facing west, yaw = pi).
    entry_x: float = -2.30                # world x after crossing the wall gap
    entry_y: float = -1.05                # world y while crossing the gap
    lane_y: float = 0.0                   # world y of the L2 approach lane
    entry_yaw: float = math.pi            # heading while entering (west)
    approach_yaw: float = math.pi / 2     # facing north, right side east
    waypoint_tol: float = 0.05            # m; entry waypoint tolerance
    yaw_tol: float = 0.08                 # rad; alignment tolerance
    entry_speed: float = 0.25             # m/s; entry moves
    rotate_speed: float = 0.8             # rad/s; alignment rotation

    # Step detection (BT08M) and lateral motion.
    bt08m_approach_threshold: float = 0.12  # m; approach trigger
    climb_speed: float = 0.10             # m/s; lateral moves after the lift
    step4_speed: float = 0.05             # m/s; slow creep while retracting the
                                          # right legs
    final_margin: float = 0.10            # m; extra travel in FINAL after the
                                          # left photogate trips, so the left
                                          # wheels themselves land on L2

    # Leg geometry for the L2 step (0.30 m above L1).
    lift_height: float = 0.36             # chassis lift above nominal, m
    step_height: float = 0.34             # wheel plane above the current floor
                                          # = 0.30 m step + 0.04 m clearance
    leg_rate: float = 0.05                # m/s; max leg command speed (rate limit)
    # The position servos sag under load (error = force / kp): ~0.01 m when
    # holding the chassis, ~0.02 m on the two legs that briefly carry the
    # whole chassis during a single-side wheel lift. The tolerance must cover
    # that sag or the FSM never sees "reached".
    leg_tol: float = 0.025                # leg position reached tolerance, m

    # Safety.
    max_tilt: float = 0.50                # rad; abort if roll/pitch exceed this
    move_timeout: float = 30.0            # s; abort a sensor-driven move


@dataclass
class Observation:
    bt08m: Optional[list] = None            # 8 floats
    photogate: Optional[list] = None        # 4 ints
    x: Optional[float] = None               # odom world x
    y: Optional[float] = None               # odom world y
    yaw: Optional[float] = None             # odom world yaw
    roll: Optional[float] = None            # odom roll, rad
    pitch: Optional[float] = None           # odom pitch, rad
    leg_positions: Optional[list] = None    # 4 floats, qpos of joint1..4
    time: float = 0.0                       # sim clock, s


@dataclass
class Commands:
    chassis_vel: Optional[tuple] = None     # (vx, vy, wz) body frame
    leg_targets: Optional[list] = None      # 4 floats, qpos of joint1..4
    done: bool = False


def _stop() -> Commands:
    return Commands(chassis_vel=(0.0, 0.0, 0.0))


class StairClimbFSM:
    def __init__(self, params: Optional[FsmParams] = None):
        self.p = params or FsmParams()
        self.state = ENTRY_EAST
        self._last_leg_targets: Optional[list] = None
        self._move_start: Optional[float] = None
        self._final_ref: Optional[float] = None

    # ------------------------------------------------------------------ #
    # Public entry point
    # ------------------------------------------------------------------ #
    def update(self, obs: Observation) -> Commands:
        handler = getattr(self, "_state_" + self.state.lower(), None)
        if handler is None:
            return Commands(done=True)
        return handler(obs)

    def reset(self) -> None:
        self.state = ENTRY_EAST
        self._last_leg_targets = None
        self._move_start = None
        self._final_ref = None

    # ------------------------------------------------------------------ #
    # Shared helpers
    # ------------------------------------------------------------------ #
    def _safety_abort(self, obs: Observation) -> bool:
        tilt = max(abs(obs.roll or 0.0), abs(obs.pitch or 0.0))
        if tilt > self.p.max_tilt:
            self.state = ABORT
            return True
        return False

    def _legs_reached(self, obs: Observation, targets: list) -> bool:
        if obs.leg_positions is None or len(obs.leg_positions) < 4:
            return False
        return all(
            abs(obs.leg_positions[i] - targets[i]) <= self.p.leg_tol
            for i in range(4)
        )

    def _legs(self, targets: list) -> Commands:
        self._last_leg_targets = list(targets)
        return Commands(chassis_vel=(0.0, 0.0, 0.0), leg_targets=self._last_leg_targets)

    def _move_hold(self, vx: float, vy: float, wz: float = 0.0) -> Commands:
        """Lateral/linear move while holding the current leg targets."""
        return Commands(chassis_vel=(vx, vy, wz), leg_targets=self._last_leg_targets)

    def _world_vel(self, obs: Observation, wx: float, wy: float) -> tuple:
        """Convert a world-frame planar velocity to the body frame."""
        yaw = obs.yaw if obs.yaw is not None else 0.0
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * wx + s * wy, -s * wx + c * wy, 0.0)

    def _move_timed_out(self, obs: Observation) -> bool:
        if self._move_start is None:
            self._move_start = obs.time
        if obs.time - self._move_start > self.p.move_timeout:
            self.state = ABORT
            return True
        return False

    @staticmethod
    def _photogate_on_step(obs: Observation, index: int) -> bool:
        if obs.photogate is None or len(obs.photogate) <= index:
            return False
        return obs.photogate[index] == 0

    # ------------------------------------------------------------------ #
    # Entry: yellow transfer -> L1 -> L2 approach lane
    # ------------------------------------------------------------------ #
    def _state_entry_east(self, obs: Observation) -> Commands:
        if obs.x is None or obs.yaw is None:
            return _stop()
        if obs.x >= self.p.entry_x - self.p.waypoint_tol:
            self._move_start = None
            self.state = ENTRY_NORTH
            return _stop()
        return Commands(chassis_vel=self._world_vel(obs, self.p.entry_speed, 0.0),
                        leg_targets=self._last_leg_targets)

    def _state_entry_north(self, obs: Observation) -> Commands:
        if obs.y is None or obs.yaw is None:
            return _stop()
        if obs.y >= self.p.lane_y - self.p.waypoint_tol:
            self._move_start = None
            self.state = ALIGN
            return _stop()
        return Commands(chassis_vel=self._world_vel(obs, 0.0, self.p.entry_speed),
                        leg_targets=self._last_leg_targets)

    def _state_align(self, obs: Observation) -> Commands:
        if obs.yaw is None:
            return _stop()
        dyaw = wrap_angle(self.p.approach_yaw - obs.yaw)
        if abs(dyaw) <= self.p.yaw_tol:
            self._move_start = None
            self.state = APPROACH
            return _stop()
        # Rotate the short way round.
        return Commands(
            chassis_vel=(0.0, 0.0, math.copysign(self.p.rotate_speed, dyaw)),
            leg_targets=self._last_leg_targets,
        )

    # ------------------------------------------------------------------ #
    # Approach (BT08M trigger), stop, lift the chassis
    # ------------------------------------------------------------------ #
    def _state_approach(self, obs: Observation) -> Commands:
        if self._safety_abort(obs):
            return _stop()
        if self._move_timed_out(obs):
            return _stop()

        if obs.bt08m is not None and len(obs.bt08m) >= 8:
            right = [obs.bt08m[i] for i in BT08M_RIGHT]
            if any(0.0 < d < self.p.bt08m_approach_threshold for d in right):
                self._move_start = None
                self.state = LIFT
                return _stop()

        # Right side faces the L2 west face: lateral command toward body -Y.
        return self._move_hold(0.0, -self.p.climb_speed, 0.0)

    def _state_lift(self, obs: Observation) -> Commands:
        if self._safety_abort(obs):
            return _stop()

        targets = [self.p.lift_height] * 4
        if self._legs_reached(obs, targets):
            self.state = RIGHT
            self._last_leg_targets = targets
            return Commands(chassis_vel=(0.0, 0.0, 0.0), leg_targets=targets)
        return self._legs(targets)

    # ------------------------------------------------------------------ #
    # Right wheels up to the L2 plane
    # ------------------------------------------------------------------ #
    def _state_right(self, obs: Observation) -> Commands:
        if self._safety_abort(obs):
            return _stop()

        targets = [self.p.lift_height] * 4
        for i in RIGHT_LEGS:
            targets[i] = self.p.lift_height - self.p.step_height

        if self._legs_reached(obs, targets):
            self.state = CROSS
            self._move_start = None
            self._last_leg_targets = targets
            return Commands(chassis_vel=(0.0, 0.0, 0.0), leg_targets=targets)

        # Retract the right legs while creeping toward the step: the lifted
        # wheels reach the L2 plane early, so the platform takes part of the
        # load and the left support wheels stay planted.
        return Commands(chassis_vel=(0.0, -self.p.step4_speed, 0.0),
                        leg_targets=targets)

    # ------------------------------------------------------------------ #
    # Strafe until the left side is over L2 (platform is deep enough)
    # ------------------------------------------------------------------ #
    def _state_cross(self, obs: Observation) -> Commands:
        if self._safety_abort(obs):
            return _stop()
        if self._move_timed_out(obs):
            return _stop()

        # The L2 platform is 3 x 3 m: move until the left photogate (the
        # trailing side) is over the platform, so the left wheels sit right
        # at the edge before they are raised.  Waiting only for the chassis
        # centre would leave the left wheels ~0.26 m short and force a large
        # roll when the left legs retract.
        if self._photogate_on_step(obs, PHOTOGATE_LEFT):
            self._move_start = None
            self.state = LEFT
            return _stop()

        return self._move_hold(0.0, -self.p.climb_speed, 0.0)

    # ------------------------------------------------------------------ #
    # Left wheels up to the L2 plane, final strafe
    # ------------------------------------------------------------------ #
    def _state_left(self, obs: Observation) -> Commands:
        if self._safety_abort(obs):
            return _stop()

        # Right legs stay at lift - step (already on L2); the left legs
        # retract to the same height so their wheels rise to the L2 plane.
        targets = [self.p.lift_height - self.p.step_height] * 4

        if self._legs_reached(obs, targets):
            self.state = FINAL
            self._move_start = None
            self._final_ref = None
            self._last_leg_targets = targets
            return Commands(chassis_vel=(0.0, 0.0, 0.0), leg_targets=targets)
        return self._legs(targets)

    def _state_final(self, obs: Observation) -> Commands:
        if self._safety_abort(obs):
            return _stop()
        if self._move_timed_out(obs):
            return _stop()

        if self._photogate_on_step(obs, PHOTOGATE_LEFT):
            if self._final_ref is None:
                self._final_ref = obs.x
            # The left photogate (y=0.5005) sits slightly inside of the left
            # wheels (y~0.55): keep moving along +x a margin so the wheels
            # themselves land on the platform instead of hanging off the edge.
            if obs.x is not None and obs.x - self._final_ref >= self.p.final_margin:
                self._move_start = None
                self._final_ref = None
                self.state = DONE
                return _stop()

        return self._move_hold(0.0, -self.p.climb_speed, 0.0)

    # ------------------------------------------------------------------ #
    # Terminal states
    # ------------------------------------------------------------------ #
    def _state_done(self, obs: Observation) -> Commands:
        # Hold the final leg targets; the robot stays on the platform.
        return Commands(chassis_vel=(0.0, 0.0, 0.0),
                        leg_targets=self._last_leg_targets, done=True)

    def _state_abort(self, obs: Observation) -> Commands:
        return Commands(chassis_vel=(0.0, 0.0, 0.0),
                        leg_targets=self._last_leg_targets, done=True)
