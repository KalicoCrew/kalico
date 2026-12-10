"""MPC learns ambient while the heater output is not clipped."""

from types import SimpleNamespace

import pytest

from klippy.extras import control_mpc

PROFILE = {
    "block_heat_capacity": 20.0,
    "ambient_transfer": 0.1,
    "target_reach_time": 2.0,
    "heater_power": 40.0,
    "smoothing": 0.83,
    "sensor_responsiveness": 0.2,
    "min_ambient_change": 1.0,
    "steady_state_rate": 0.5,
    "filament_diameter": 1.75,
    "filament_density": 1.2,
    "filament_heat_capacity": 1.8,
    "maximum_retract": 2.0,
    "filament_temp_src": (control_mpc.FILAMENT_TEMP_SRC_AMBIENT,),
    "ambient_temp_sensor": None,
    "cooling_fan": None,
    "fan_ambient_transfer": [],
}


@pytest.mark.parametrize(
    "last_power, learns",
    [(20.0, True), (40.0, False), (0.0, False)],
    ids=["partial", "full", "off"],
)
def test_ambient_learning_follows_heater_output(last_power, learns):
    heater = SimpleNamespace(
        get_max_power=lambda: 1.0,
        set_pwm=lambda read_time, value: None,
        printer=SimpleNamespace(get_reactor=lambda: None),
    )
    mpc = control_mpc.ControlMPC(
        PROFILE, heater, load_clean=True, register=False
    )
    mpc.last_power = last_power

    # The sensor reads well above the model, so the block is not steady and
    # only the heater output decides whether ambient is learned.
    mpc.temperature_update(10.0, 60.0, 0.0)

    learned = mpc.state_ambient_temp != control_mpc.AMBIENT_TEMP
    assert learned == learns
