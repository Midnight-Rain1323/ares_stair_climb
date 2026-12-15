"""Unit tests for the upper-platform (L2) ROS-free state machine."""

import math

import pytest

from ares_stair_climb.fsm import (
    ALIGN,
    APPROACH,
    CROSS,
    DONE,
    ENTRY_EAST,
    ENTRY_NORTH,
    FINAL,
    LIFT,
    LEFT,
    RIGHT,
    FsmParams,
    Observation,
    StairClimbFSM,
    ramp_towards,
)


def _step_obs(**kw):
    base = dict(
        bt08m=[4.0] * 8,
        photogate=[1, 1, 1, 1],
        x=-3.797, y=-1.05, yaw=math.pi,
        roll=0.0, pitch=0.0,
        leg_positions=[0.0, 0.0, 0.0, 0.0],
        time=0.0,
    )
    base.update(kw)
    return Observation(**base)


def test_initial_state_is_entry_east():
    assert StairClimbFSM().state == ENTRY_EAST


def test_entry_east_drives_world_east_and_advances():
    fsm = StairClimbFSM()
    cmd = fsm.update(_step_obs(x=-3.5))
    # yaw = pi: world +x is body -x.
    assert cmd.chassis_vel[0] == pytest.approx(-fsm.p.entry_speed, abs=1e-9)
    assert cmd.chassis_vel[1] == pytest.approx(0.0, abs=1e-9)
    assert fsm.state == ENTRY_EAST
    fsm.update(_step_obs(x=fsm.p.entry_x))
    assert fsm.state == ENTRY_NORTH


def test_entry_north_drives_world_north_and_advances():
    fsm = StairClimbFSM()
    fsm.state = ENTRY_NORTH
    cmd = fsm.update(_step_obs(y=-0.5))
    # yaw = pi: world +y is body -y.
    assert cmd.chassis_vel[1] == pytest.approx(-fsm.p.entry_speed, abs=1e-9)
    fsm.update(_step_obs(y=fsm.p.lane_y))
    assert fsm.state == ALIGN


def test_align_rotates_the_short_way_and_advances():
    fsm = StairClimbFSM()
    fsm.state = ALIGN
    # pi -> pi/2 is clockwise: negative yaw rate.
    cmd = fsm.update(_step_obs(yaw=math.pi))
    assert cmd.chassis_vel == (0.0, 0.0, -fsm.p.rotate_speed)
    fsm.update(_step_obs(yaw=fsm.p.approach_yaw))
    assert fsm.state == APPROACH


def test_approach_bt08m_triggers_lift():
    fsm = StairClimbFSM()
    fsm.state = APPROACH
    cmd = fsm.update(_step_obs(bt08m=[4.0] * 8, time=1.0))
    assert fsm.state == APPROACH
    assert cmd.chassis_vel == (0.0, -fsm.p.climb_speed, 0.0)
    # Right beam sees the L2 face -> stop and lift.
    fsm.update(_step_obs(bt08m=[4.0] * 6 + [0.08, 0.09], time=2.0))
    assert fsm.state == LIFT


def test_lift_commands_all_legs():
    fsm = StairClimbFSM()
    fsm.state = LIFT
    cmd = fsm.update(_step_obs())
    assert cmd.leg_targets == [fsm.p.lift_height] * 4
    assert fsm.state == LIFT
    fsm.update(_step_obs(leg_positions=[fsm.p.lift_height] * 4))
    assert fsm.state == RIGHT


def test_right_legs_rise_to_platform_plane():
    fsm = StairClimbFSM()
    fsm.state = RIGHT
    cmd = fsm.update(_step_obs(leg_positions=[fsm.p.lift_height] * 4))
    expected = [fsm.p.lift_height] * 4
    expected[0] = fsm.p.lift_height - fsm.p.step_height
    expected[3] = fsm.p.lift_height - fsm.p.step_height
    assert cmd.leg_targets == expected
    # The right wheels rise while the robot creeps toward the platform.
    assert cmd.chassis_vel == (0.0, -fsm.p.step4_speed, 0.0)
    fsm.update(_step_obs(leg_positions=expected))
    assert fsm.state == CROSS


def test_cross_left_photogate_confirms_crossing():
    fsm = StairClimbFSM()
    fsm.state = CROSS
    cmd = fsm.update(_step_obs(photogate=[1, 1, 1, 1], time=1.0))
    assert fsm.state == CROSS
    assert cmd.chassis_vel == (0.0, -fsm.p.climb_speed, 0.0)
    # The chassis centre is over L2 but the trailing (left) side is not:
    # the platform is deep, so keep moving until the left photogate trips.
    fsm.update(_step_obs(photogate=[0, 1, 1, 0], time=2.0))
    assert fsm.state == CROSS
    fsm.update(_step_obs(photogate=[1, 0, 1, 0], time=3.0))
    assert fsm.state == LEFT


def test_left_legs_rise_to_platform_plane():
    fsm = StairClimbFSM()
    fsm.state = LEFT
    cmd = fsm.update(_step_obs(leg_positions=[fsm.p.lift_height] * 4))
    expected = [fsm.p.lift_height - fsm.p.step_height] * 4
    assert cmd.leg_targets == expected
    fsm.update(_step_obs(leg_positions=expected))
    assert fsm.state == FINAL


def test_final_x_margin_finishes():
    fsm = StairClimbFSM()
    fsm.state = FINAL
    fsm.update(_step_obs(photogate=[1, 0, 1, 0], time=1.0, x=0.0))
    assert fsm.state == FINAL
    # Left photogate trips; keep moving along +x until the margin is covered.
    fsm.update(_step_obs(photogate=[1, 0, 1, 0], time=2.0, x=0.05))
    assert fsm.state == FINAL
    fsm.update(_step_obs(photogate=[1, 0, 1, 0], time=3.0, x=fsm.p.final_margin))
    assert fsm.state == DONE


def test_world_velocity_conversion():
    fsm = StairClimbFSM()
    vx, vy, _ = fsm._world_vel(_step_obs(yaw=math.pi), 0.25, 0.0)
    assert vx == pytest.approx(-0.25)
    assert vy == pytest.approx(0.0, abs=1e-9)
    vx, vy, _ = fsm._world_vel(_step_obs(yaw=math.pi / 2), 0.25, 0.0)
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy == pytest.approx(-0.25)


def test_full_sequence_reaches_done():
    fsm = StairClimbFSM()
    states_seen = []
    obs = _step_obs(time=0.0)
    for _ in range(1000):
        cmd = fsm.update(obs)
        states_seen.append(fsm.state)
        if cmd.done:
            break
        if cmd.leg_targets is not None:
            obs.leg_positions = list(cmd.leg_targets)
        # Advance the robot according to the current state.
        if fsm.state == ENTRY_EAST:
            obs.x = min(obs.x + 0.05, fsm.p.entry_x)
        elif fsm.state == ENTRY_NORTH:
            obs.y = min(obs.y + 0.05, fsm.p.lane_y)
        elif fsm.state == ALIGN:
            obs.yaw = max(obs.yaw - 0.2, fsm.p.approach_yaw)
        elif fsm.state == APPROACH:
            obs.bt08m = [4.0] * 6 + [0.05, 0.05]
        elif fsm.state == CROSS:
            obs.photogate = [1, 0, 1, 0]
        elif fsm.state == FINAL:
            obs.photogate = [1, 0, 1, 0]
            obs.x += 0.05
        obs.time += 0.02

    assert fsm.state == DONE
    assert DONE in states_seen


def test_tilt_aborts():
    fsm = StairClimbFSM()
    fsm.state = LIFT
    fsm.update(_step_obs(roll=0.6))
    assert fsm.state == "ABORT"


def test_move_timeout_aborts():
    fsm = StairClimbFSM()
    fsm.state = APPROACH
    # No BT08M trigger for longer than the timeout -> ABORT.
    fsm.update(_step_obs(time=0.0))
    fsm.update(_step_obs(time=fsm.p.move_timeout + 1.0))
    assert fsm.state == "ABORT"


def test_ramp_towards_rate_limits():
    assert ramp_towards([0.0, 0.0], [0.2, -0.2], 0.05) == [0.05, -0.05]
    assert ramp_towards([0.19, 0.0], [0.2, 0.0], 0.05) == [0.2, 0.0]
    assert ramp_towards([0.5, 0.5], [0.5, 0.5], 0.05) == [0.5, 0.5]


def test_params_match_yaml():
    """The YAML is the single source of truth: FsmParams defaults must match it."""
    import yaml
    from pathlib import Path

    yaml_path = Path(__file__).resolve().parents[1] / "config" / "stair_climb.yaml"
    declared = yaml.safe_load(yaml_path.read_text())["ares_stair_climb"]["ros__parameters"]

    fsm = FsmParams()
    for name in declared:
        assert hasattr(fsm, name), f"YAML param '{name}' missing from FsmParams"
        assert abs(getattr(fsm, name) - declared[name]) < 1e-9, (
            f"FsmParams.{name}={getattr(fsm, name)} != YAML {declared[name]}"
        )
    for name in fsm.__dataclass_fields__:
        assert name in declared, f"FsmParams.{name} missing from YAML"
