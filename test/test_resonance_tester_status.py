"""The resonance_tester object reports the shaper types this firmware supports."""

from klippy.extras import shaper_defs
from klippy.extras.resonance_tester import ResonanceTester


def test_status_lists_supported_shapers():
    status = ResonanceTester.get_status(None, 0.0)

    assert status["shapers"] == [s.name for s in shaper_defs.INPUT_SHAPERS]
    assert "mzv" in status["shapers"]


def test_status_lists_supported_smoothers():
    status = ResonanceTester.get_status(None, 0.0)

    assert status["smoothers"] == [s.name for s in shaper_defs.INPUT_SMOOTHERS]
    assert "smooth_zv" in status["smoothers"]
