"""MPC ambient learning pauses only while the heater output stays clipped."""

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
PERIOD = 0.3


def make_mpc():
    reactor = SimpleNamespace(register_async_callback=lambda callback: None)
    heater = SimpleNamespace(
        get_max_power=lambda: 1.0,
        set_pwm=lambda read_time, value: None,
        printer=SimpleNamespace(get_reactor=lambda: reactor),
    )
    return control_mpc.ControlMPC(
        PROFILE, heater, load_clean=True, register=False
    )


@pytest.mark.parametrize(
    "clipped_updates, learns",
    [(0, True), (1, True), (5, False)],
    ids=["partial", "brief-clip", "held-clip"],
)
def test_ambient_learning_pauses_only_on_held_clip(clipped_updates, learns):
    mpc = make_mpc()
    read_time = 10.0
    # A small target above the block asks for partial (unclipped) power
    mpc.temperature_update(read_time, control_mpc.AMBIENT_TEMP, 26.0)
    assert 0.0 < mpc.last_power < PROFILE["heater_power"]
    # Heater off: output clipped at zero for this many updates
    for _ in range(clipped_updates):
        read_time += PERIOD
        mpc.temperature_update(read_time, control_mpc.AMBIENT_TEMP, 0.0)

    # The sensor reads well above the model, so the block is not steady and
    # only the clip history decides whether ambient is learned.
    ambient = mpc.state_ambient_temp
    mpc.temperature_update(read_time + PERIOD, 60.0, 0.0)

    assert (mpc.state_ambient_temp != ambient) == learns
