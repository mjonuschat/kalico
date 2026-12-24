# Test the calculation of the phase stepping calibration
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import pytest

pytest.importorskip("numpy")
from phase_printer_sim import (  # noqa: E402
    ERRORS,
    LIS2DW,
    Motor,
    Printer,
    farther,
)

from klippy.extras import phase_calibrate_math as pc  # noqa: E402

ONE, TWO = ERRORS
TOPS = (62.5, 200.0, 500.0)


def printer_with(count=1, sense=1, **options):
    motors = [Motor(ONE), Motor(TWO, sense, offset=300.0, felt=farther)]
    return Printer(motors[:count], **options)


def surveys(printer, tops=TOPS, low=12.5):
    """Per direction two surveys."""
    return [
        [
            pc.survey([printer.sweep(top, d) for top in tops], low)
            for _ in range(2)
        ]
        for d in (1, -1)
    ]


@pytest.mark.parametrize("frames", [(60.0,), (100.0,), (68.0, 98.0)])
def test_speeds_follow_the_resonance(frames):
    printer = printer_with(frames=frames)
    speeds = pc.pick_speeds(surveys(printer), 12.5, 500.0)
    for frame in frames:
        for h in pc.HARMONICS:
            nearest = min(speeds, key=lambda v: abs(v - frame / h))
            assert nearest == pytest.approx(frame / h, rel=0.07), (frame, h)
    ratios = [b / a for a, b in zip(speeds, speeds[1:])]
    assert max(ratios) < 2.01 and min(ratios) > 1.05
    assert speeds[0] == 12.5 and speeds[-1] == 500.0


def test_a_harmonic_is_measured_up_to_the_band_of_the_chip():
    printer = printer_with(chip=LIS2DW)
    curve = surveys(printer)[0][0]
    for h in pc.HARMONICS:
        top = min(500.0, 600.0 / h)
        assert 0.85 * top < curve[h][0].max() <= top
    assert set(pc.sizes(printer.steady(200.0, 1))) == {1, 2}
