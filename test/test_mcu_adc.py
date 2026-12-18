# Copyright (C) 2026 Bernhard Berger
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
from unittest.mock import Mock

import pytest

from klippy import mcu, msgproto


def _setup_adc(batched):
    query = (
        "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
        " rest_ticks=%u"
    )
    response = "analog_in_state oid=%c next_clock=%u"
    if batched:
        query += " bytes_per_report=%c"
        response += " values=%*s"
    else:
        response += " value=%hu"
    query += " min_value=%hu max_value=%hu range_check_count=%c"
    parser = msgproto.MessageParser()
    data = {"commands": {query: 10}, "responses": {response: 11}}
    parser.process_identify(json.dumps(data).encode(), decompress=False)

    chip = Mock()
    chip._serial.get_msgparser.return_value = parser
    chip.lookup_command = parser.lookup_command
    chip.try_lookup_command = lambda fmt: mcu.MCU.try_lookup_command(chip, fmt)
    chip.create_oid.return_value = 7
    chip.get_query_slot.return_value = 100
    chip.get_constant_float.return_value = 4095.0
    chip.seconds_to_clock.side_effect = lambda t: int(t * 1000)
    chip.clock32_to_clock64.side_effect = lambda clock: clock + (1 << 32)
    chip.clock_to_print_time.side_effect = lambda clock: clock / 1000.0
    adc = mcu.MCU_adc(chip, {"pin": "PA0"})
    callback = Mock()
    adc.setup_adc_sample(0.001, 8, minval=0.1, maxval=0.9, range_check_count=4)
    adc.setup_adc_callback(0.3, callback)
    chip.register_config_callback.call_args.args[0]()
    cmd = chip.add_config_cmd.call_args
    assert cmd.kwargs["is_init"]
    encoded = parser.create_command(cmd.args[0])
    fields, _ = parser.lookup_command(query).parse(encoded, 0)
    assert fields == {
        "oid": 7,
        "clock": 100,
        "sample_ticks": 1,
        "sample_count": 8,
        "rest_ticks": 300,
        "min_value": 3276,
        "max_value": 29484,
        "range_check_count": 4,
        **({"bytes_per_report": 2} if batched else {}),
    }
    handle, name, oid = chip.register_response.call_args.args
    assert (name, oid) == ("analog_in_state", 7)

    def report(**params):
        params.update(oid=oid, next_clock=100)
        handle(parser.create_dummy_response(name, params))

    return adc, callback, report


@pytest.mark.parametrize("batched", [False, True])
@pytest.mark.parametrize("raw", [0, 0x1234, 4095 * 8])
def test_adc_report(batched, raw):
    adc, callback, report = _setup_adc(batched)
    if batched:
        report(values=raw.to_bytes(2, "little"))
    else:
        report(value=raw)
    time = ((1 << 32) - 200) / 1000.0
    value = pytest.approx(raw / (4095 * 8))
    callback.assert_called_once_with(time, value)
    assert adc.get_last_value() == (value, time)


@pytest.mark.parametrize("payload", [b"", b"\x01", b"abc", b"abcd"])
def test_invalid_adc_report(payload):
    adc, callback, report = _setup_adc(True)
    report(values=b"\x34\x12")
    previous = adc.get_last_value()
    callback.reset_mock()
    report(values=payload)
    adc.get_mcu().get_printer().invoke_async_shutdown.assert_called_once()
    callback.assert_not_called()
    assert adc.get_last_value() == previous
