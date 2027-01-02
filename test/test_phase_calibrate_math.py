# Test the calculation of the phase stepping calibration
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import pytest

pytest.importorskip("numpy")
import numpy as np  # noqa: E402
from phase_printer_sim import (  # noqa: E402
    ADXL345,
    BEACON,
    ERRORS,
    LIS2DW,
    Motor,
    Printer,
    error,
    farther,
)

from klippy.extras import phase_calibrate_math as pc  # noqa: E402
from klippy.extras.phase_math import Correction  # noqa: E402

ONE, TWO = ERRORS
SPEEDS = (25.0, 45.0, 62.5, 100.0, 180.0)
TOPS = (62.5, 200.0, 500.0)


def printer_with(count=1, sense=1, **options):
    motors = [Motor(ONE), Motor(TWO, sense, offset=300.0, felt=farther)]
    return Printer(motors[:count], **options)


def identify(printer, direction, speeds=SPEEDS):
    """{harmonic: [Point]} as the calibration measures them."""
    points = {h: [] for h in pc.HARMONICS}
    motors = printer.motors
    old = [m.correction for m in motors]
    for speed in speeds:
        plain = printer.steady(speed, direction)
        probes = []
        for motor, before in zip(motors, old):
            runs = []
            for c in pc.PROBES:
                terms = [pc.to_term(h, c) for h in pc.HARMONICS]
                motor.correction = Correction(terms, terms)
                runs.append(printer.steady(speed, direction))
            motor.correction = before
            probes.append(runs)
        for h, p in pc.identify(plain, probes).items():
            points[h].append(p)
    return points


def apply(printer, direction, solutions):
    """solutions: {harmonic: Solution}"""
    for i, motor in enumerate(printer.motors):
        terms = [
            pc.to_term(h, s.values[i], s.fade) for h, s in solutions.items()
        ]
        motor.correction = Correction(terms, terms)


def left(printer, direction, solutions, speeds=SPEEDS):
    """{harmonic: part of the vibration that is left}"""
    for m in printer.motors:
        m.correction = None
    before = [pc.sizes(printer.steady(v, direction)) for v in speeds]
    apply(printer, direction, solutions)
    after = [pc.sizes(printer.steady(v, direction)) for v in speeds]

    def total(runs, h):
        return np.sqrt(sum(pc.size(r[h]) ** 2 for r in runs if h in r))

    return {h: total(after, h) / total(before, h) for h in solutions}


@pytest.mark.parametrize(
    "motors,direction,chip",
    [
        ((1,), 1, BEACON),
        ((2,), -1, ADXL345),
        ((2, -1), 1, LIS2DW),
        ((2, -1), -1, ADXL345),
    ],
)
def test_solve_finds_the_errors(motors, direction, chip):
    printer = printer_with(*motors, chip=chip)
    points = identify(printer, direction)
    senses = [m.sense for m in printer.motors]
    solutions = {
        h: pc.Solution(pc.solve(p, senses), None) for h, p in points.items()
    }
    for h, solution in solutions.items():
        for motor, c in zip(printer.motors, solution.values):
            assert abs(c + motor.errors[h]) < 0.05 * abs(motor.errors[h]), h
    assert max(left(printer, direction, solutions).values()) < 0.1


def test_motors_felt_the_same_way_share_the_correction():
    printer = Printer([Motor(ONE), Motor(TWO)])
    points = identify(printer, 1)
    one, two = pc.solve(points[1], [1, 1])
    assert abs(one - two) < 0.1 * abs(one)
    assert abs(one + two + ONE[1] + TWO[1]) < 0.05 * abs(one)


def test_a_correction_is_limited():
    printer = Printer([Motor({2: error(0.2, 1.0)})])
    (c,) = pc.solve(identify(printer, 1)[2], [1])
    assert abs(c) == pytest.approx(0.06)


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


@pytest.mark.parametrize("h", [4, 2])
def test_fade_goes_to_the_harmonic_that_needs_it(h):
    printer = printer_with(2, turning={h: 0.03})
    speeds = (15.0, 25.0, 37.5, 50.0, 75.0, 120.0, 200.0)
    points = identify(printer, 1, speeds)
    solutions = pc.fit(points, [1, 1])
    assert set(solutions) == {1, 2, 4}
    for other in {1, 2, 4} - {h}:
        assert solutions[other].fade is None, other
    start, end = solutions[h].fade
    assert 12.0 < start < end < 200.0
    assert left(printer, 1, solutions, speeds)[h] < 0.5
    # at no speed clearly more than before
    for v in speeds:
        for m in printer.motors:
            m.correction = None
        before = pc.size(pc.sizes(printer.steady(v, 1))[h])
        apply(printer, 1, solutions)
        after = pc.size(pc.sizes(printer.steady(v, 1))[h])
        assert after < 1.15 * before + 0.05


def test_a_harmonic_that_does_not_shake_at_speed_fades_out():
    """Nothing is harmed at a measured speed, but a correction could be at
    others."""
    printer = Printer([Motor({1: ONE[1], 4: ONE[4]})], turning={4: 0.012})
    answer = printer.answer
    # nothing above 300 Hz reaches the head
    printer.answer = lambda hz: answer(hz) / (1 + (np.asarray(hz) / 300) ** 8)
    speeds = (15.0, 25.0, 37.5, 50.0, 100.0, 200.0)
    solutions = pc.fit(identify(printer, 1, speeds), [1])
    assert solutions[4].fade is not None and solutions[1].fade is None
    assert left(printer, 1, solutions, speeds)[4] < 0.2


def test_a_second_harmonic_that_needs_a_fade_is_left_out():
    printer = printer_with(turning={2: 0.03, 4: 0.03})
    speeds = (15.0, 25.0, 37.5, 50.0, 75.0, 120.0, 200.0)
    points = identify(printer, 1, speeds)
    solutions = pc.fit(points, [1])
    fading = [h for h, s in solutions.items() if s.fade]
    assert len(fading) == 1 and len(solutions) == 2 and 1 in solutions
    ((_, reason),) = pc.why_left_out(points, solutions, [1]).items()
    assert reason == "needs a fade, which another harmonic has"


def test_a_harmonic_that_is_not_there_is_left_out():
    printer = Printer([Motor({1: ONE[1]})], chip=ADXL345)
    points = identify(printer, 1)
    solutions = pc.fit(points, [1])
    assert set(solutions) == {1}
    assert pc.why_left_out(points, solutions, [1]) == {
        2: "too small to measure",
        4: "too small to measure",
    }
    points[4] = []
    assert pc.why_left_out(points, solutions, [1])[4] == (
        "beyond the accelerometer's range"
    )


def test_a_harmonic_measured_at_one_speed_only():
    printer = printer_with()
    solutions = pc.fit(identify(printer, 1, (50.0,)), [1])
    assert solutions and all(s.fade is None for s in solutions.values())


def test_refining_reduces_what_is_left():
    printer = printer_with()
    points = identify(printer, 1)
    # the answer to the probes is taken 20 % too large
    wrong = {
        h: [p._replace(answers=[1.2 * g for g in p.answers]) for p in ps]
        for h, ps in points.items()
    }
    first = pc.fit(wrong, [1])
    apply(printer, 1, first)
    rest = [pc.sizes(printer.steady(v, 1)) for v in SPEEDS]
    second = pc.refine(wrong, rest, first, [1])
    before, after = left(printer, 1, first), left(printer, 1, second)
    for h in pc.HARMONICS:
        assert after[h] < before[h] / 3


def curve(sizes, noise=0.0, seed=0):
    speeds = np.geomspace(12.5, 500.0, 60)
    rng = np.random.default_rng(seed)
    values = sizes(speeds) * (1.0 + rng.normal(0, noise, len(speeds)))
    return speeds, np.abs(values)


def flat(speeds):
    return 5.0 / (1.0 + (speeds / 50.0) ** 2)


def test_helps():
    one, two = curve(flat, 0.03, 1), curve(flat, 0.03, 2)

    def helps(after, fade=None):
        return pc.helps(1, one, two, curve(after, 0.03, 3), fade)

    assert helps(lambda v: 0.2 * flat(v))
    # no more than two sweeps differ
    assert not helps(flat)
    # much larger at one speed
    assert not helps(lambda v: np.where(abs(v - 200) < 30, 4, 0.2) * flat(v))
    # a little larger where it was tiny
    tiny = lambda v: np.where(v > 150, 1.6, 0.02) * flat(v)  # noqa: E731
    assert not helps(lambda v: tiny(v) * np.where(v > 150, 2, 1))
    dies = lambda v: flat(v) / (1 + (v / 150) ** 4)  # noqa: E731
    one, two = curve(dies, 0.03, 1), curve(dies, 0.03, 2)
    assert helps(lambda v: np.where(v > 220, 2.0, 0.02) * dies(v))
    one, two = curve(flat, 0.03, 1), curve(flat, 0.03, 2)
    # only below the end of its fade
    low = lambda v: np.where(v < 60, 0.2, 1.0) * flat(v)  # noqa: E731
    assert helps(low, fade=(30.0, 60.0))
    # what happens above the fade is not its doing
    high = lambda v: np.where(v < 60, 0.2, 1.5) * flat(v)  # noqa: E731
    assert helps(high, fade=(30.0, 60.0))


def test_helps_where_a_resonance_is_small_motion_at_a_high_speed():
    v = np.geomspace(12.5, 300.0, 400)
    low = 4.0 * (12.5 / v) ** 2
    resonance = np.exp(-((np.log(v / 120.0) / 0.15) ** 2))
    one = (v, 1.05 * low + resonance)
    two = (v, 0.95 * low + resonance)
    assert pc.helps(1, one, two, (v, low + 0.3 * resonance))
    assert not pc.helps(1, one, two, (v, low + resonance))
