from unittest.mock import Mock

import pytest

from klippy.extras.resonance_tester import suspend_limits
from klippy.kinematics.limited_cartesian import LimitedCartKinematics
from klippy.kinematics.limited_corexy import LimitedCoreXYKinematics
from klippy.toolhead import Move

MAX_VELOCITY = 300.0
# Peak values of the simulated sweep
TEST_ACCEL = 10125.0
TEST_VELOCITY = 18.75


def limited_corexy():
    kin = LimitedCoreXYKinematics.__new__(LimitedCoreXYKinematics)
    kin.max_x_accel = 1200.0
    kin.max_y_accel = 900.0
    return kin


def limited_cartesian():
    kin = LimitedCartKinematics.__new__(LimitedCartKinematics)
    kin.max_velocities = [200.0, 150.0, 10.0]
    kin.max_accels = [1200.0, 900.0, 100.0]
    kin.xy_hypot_accel = 1500.0
    return kin


@pytest.mark.parametrize("make_kin", [limited_corexy, limited_cartesian])
@pytest.mark.parametrize("x, y", [(1, 0), (0, 1), (1, 1), (1, -1)])
def test_resonance_limits(make_kin, x, y):
    kin = make_kin()
    kin.limits = [(-10, 10)] * 3
    kin.scale_per_axis = True
    original_kin_state = dict(vars(kin))

    toolhead = Mock(max_velocity=MAX_VELOCITY, junction_deviation=0.01)
    toolhead.get_kinematics.return_value = kin
    toolhead.get_status.return_value = {
        "max_accel": 1500.0,
        "max_velocity": MAX_VELOCITY,
        "minimum_cruise_ratio": 0.5,
    }
    printer = Mock()
    printer.lookup_object.side_effect = {
        "toolhead": toolhead,
        "gcode": Mock(),
    }.get

    def run_script(script):
        params = dict(arg.split("=") for arg in script.split()[1:])
        toolhead.max_velocity = float(params["VELOCITY"])

    gcmd = Mock(run_script=run_script)
    # Pass the same margins above the peaks as ResonanceTestExecutor does
    with suspend_limits(
        printer, TEST_ACCEL + 10.0, TEST_VELOCITY + 1.0, False, gcmd
    ):
        toolhead.max_accel = toolhead.max_accel_to_decel = TEST_ACCEL
        toolhead.get_max_velocity.return_value = (
            toolhead.max_velocity,
            toolhead.max_accel,
        )
        move = Move(toolhead, (0, 0, 0, 0), (x, y, 0, 0), TEST_VELOCITY)
        kin.check_move(move)
        assert move.accel == pytest.approx(TEST_ACCEL)
        assert move.max_cruise_v2 == pytest.approx(TEST_VELOCITY**2)

    assert toolhead.max_velocity == MAX_VELOCITY
    assert vars(kin) == original_kin_state
