# Phase stepping calibration: from recordings to corrections
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Speeds are in electrical cycles per second and sizes in um, so nothing here
# depends on the motor or the belt. The harmonic h of a motor shakes at h
# times the speed.
#
# A shift of size * sin(h * phase + angle) is the complex number
# c = -j * size * exp(j * angle): the shift is the real part of
# c * exp(j * h * phase). The head then moves by the real part of
# (a + g * c) * exp(j * h * phase), with a its vibration without the shift
# and g the printer's answer.
import cmath
import math
from collections import namedtuple

import numpy as np

from .phase_math import MAX_CORRECTION, PHASE_UNITS, Term

HARMONICS = (1, 2, 4)
PROBE = 0.02
# A probe and its opposite
PROBES = (-1j * PROBE, 1j * PROBE)
# Part of the accelerometer's sample rate up to which it is trusted
USABLE_BAND = 3.0 / 8.0
# Two motors count as felt the same way below this ratio of singular values
SAME_ANSWER = 0.1
# A change of the acceleration by less than this part of the harmonic's
# largest is not clearly worse. Compared as acceleration, because that is
# what is heard: a small motion at a high frequency counts.
CLEARLY = 0.05
# In the check at the end a correction that helps in total is given up only for
# harm of more than this part: the whole benefit would be lost
SERIOUSLY = 0.25
# A fade that leaves more by less than this part of the vibration is free
FREE = 0.01

# Windows along a sweep: until the speed has changed by this part, but at
# least some cycles and at most this many seconds
SPEED_CHANGE = 0.1
MIN_CYCLES = 6
MAX_WINDOW = 0.5
# A sweep is used from this part of the next lower one's top on
OVERLAP = 0.9
# Peaks this large against the largest of the same harmonic are measured,
# at most this many for each
PEAK_PART = 0.4
MAX_PEAKS = 2
# Speeds closer than the first ratio are one; none are further apart than
# the second
SAME_SPEED = 1.08
MAX_GAP = 2.0

TURN = 2.0 * math.pi / PHASE_UNITS

# times in seconds, accel in mm/s^2 (n x 3), for each motor its phase in
# phase units at every sample
Recording = namedtuple("Recording", "times accel phases")
# vibration and answers are complex, one value for each accelerometer axis;
# doubt is by how much the runs contradict each other
Point = namedtuple("Point", "speed vibration answers doubt")
# values: the correction c of each motor
Solution = namedtuple("Solution", "values fade")


def to_term(h, c, fade=None):
    return Term(h, abs(c), cmath.phase(1j * c) if c else 0.0, fade)


def size(z):
    return float(np.linalg.norm(z))


def _fit(times, theta, accel, speed, rate, harmonics):
    """The motion in um of each harmonic the accelerometer can follow."""
    usable = [h for h in harmonics if h * speed <= USABLE_BAND * rate]
    columns = [np.ones_like(times), times - times.mean()]
    for h in usable:
        columns += [np.cos(h * theta), -np.sin(h * theta)]
    waves = np.linalg.lstsq(np.column_stack(columns), accel, rcond=None)[0]
    return {
        h: -1000.0
        * (waves[2 + 2 * i] + 1j * waves[3 + 2 * i])
        / (2.0 * math.pi * h * speed) ** 2
        for i, h in enumerate(usable)
    }


def _sample_rate(times):
    return (len(times) - 1) / (times[-1] - times[0])


def sizes(recording, harmonics=HARMONICS):
    """{harmonic: motion in um} of a move at constant speed, seen from the
    first motor."""
    t, phase = recording.times, recording.phases[0]
    cycles = abs(phase[-1] - phase[0]) / PHASE_UNITS
    return _fit(
        t,
        TURN * phase,
        recording.accel,
        cycles / (t[-1] - t[0]),
        _sample_rate(t),
        harmonics,
    )


def senses(recording):
    """For each motor 1, or -1 if it turns against the first."""
    ends = [phase[-1] - phase[0] for phase in recording.phases]
    return [1 if end * ends[0] > 0.0 else -1 for end in ends]


######################################################################
# Sweeps
######################################################################


def _windows(recording, lowest):
    t = recording.times
    theta = TURN * recording.phases[0]
    rate = _sample_rate(t)
    speeds = np.abs(np.gradient(theta, t)) / (2.0 * math.pi)
    slope = 2.0 * speeds.max() / (t[-1] - t[0])
    center = t[0]
    while center < t[-1]:
        i = min(int(np.searchsorted(t, center)), len(t) - 1)
        speed = max(float(speeds[i]), 1e-6)
        length = max(SPEED_CHANGE * speed / slope, MIN_CYCLES / speed)
        length = min(length, MAX_WINDOW)
        a, b = np.searchsorted(t, (center - length / 2, center + length / 2))
        if speed >= lowest and a > 0 and b < len(t):
            yield (
                speed,
                _fit(
                    t[a:b],
                    theta[a:b],
                    recording.accel[a:b],
                    speed,
                    rate,
                    HARMONICS,
                ),
            )
        center += length / 2


def survey(sweeps, lowest):
    """{harmonic: (speeds, sizes)} from sweeps with different top speeds."""
    points = {h: [] for h in HARMONICS}

    def top(recording):
        phase = TURN * recording.phases[0]
        return np.abs(np.gradient(phase, recording.times)).max()

    for sweep in sorted(sweeps, key=top):
        for speed, found in _windows(sweep, lowest):
            for h, z in found.items():
                points[h].append((speed, size(z)))
        lowest = OVERLAP * top(sweep) / (2.0 * math.pi)
    return {h: tuple(np.array(sorted(p)).T) for h, p in points.items() if p}


def _at(curve, speeds):
    """Mean size near each speed."""
    known, values = curve
    result = np.interp(speeds, known, values)
    for i, v in enumerate(speeds):
        near = np.abs(known / v - 1.0) <= SPEED_CHANGE / 2.0
        if near.any():
            result[i] = values[near].mean()
    return result


def _grid(curves):
    low = max(c[0].min() for c in curves)
    high = min(c[0].max() for c in curves)
    return np.geomspace(low, high, max(int(40 * math.log(high / low)), 3))


def _peaks(pairs):
    """Speeds at which a harmonic is largest. pairs: per direction the curves
    of two sweeps, which both have to show a peak."""
    grid = _grid([curve for pair in pairs for curve in pair])
    agreed = np.max(
        [
            np.min([_at(curve, grid) for curve in pair], axis=0)
            for pair in pairs
        ],
        axis=0,
    )
    inner = agreed[1:-1]
    is_peak = (inner >= agreed[:-2]) & (inner > agreed[2:])
    is_peak &= inner >= PEAK_PART * agreed.max()
    found = sorted(
        zip(inner[is_peak], grid[1:-1][is_peak]), key=lambda x: -x[0]
    )
    chosen = []
    for _, speed in found:
        if all(max(speed / v, v / speed) > 1.2 for v in chosen):
            chosen.append(float(speed))
    return chosen[:MAX_PEAKS]


def pick_speeds(surveys, low, high):
    """The speeds to measure: the peaks of every harmonic, both ends, and more
    where a gap is large. surveys: per direction the surveys of two sweeps."""
    peaks = []
    for h in HARMONICS:
        if all(h in s for pair in surveys for s in pair):
            peaks += _peaks([[s[h] for s in pair] for pair in surveys])
    chosen = [low, high]
    for speed in sorted(peaks):
        if all(max(speed / v, v / speed) > SAME_SPEED for v in chosen):
            chosen.append(speed)
    chosen.sort()
    result = [chosen[0]]
    for speed in chosen[1:]:
        steps = math.ceil(math.log(speed / result[-1]) / math.log(MAX_GAP))
        start = result[-1]
        result += [
            start * (speed / start) ** (i / steps) for i in range(1, steps)
        ]
        result.append(speed)
    return result


######################################################################
# The correction
######################################################################


def identify(plain, probes):
    """{harmonic: Point} at one speed. probes: for each motor the recordings
    with PROBES on that motor alone."""
    base = sizes(plain)
    probed = [[sizes(r) for r in runs] for runs in probes]
    turns = senses(plain)
    cycles = abs(plain.phases[0][-1] - plain.phases[0][0]) / PHASE_UNITS
    speed = float(cycles / (plain.times[-1] - plain.times[0]))
    points = {}
    for h, vibration in base.items():
        # Opposite probes cancel in the mean
        mean = np.mean([run[h] for runs in probed for run in runs], axis=0)
        answers = []
        for (plus, minus), sense in zip(probed, turns):
            # A motor that turns the other way answers to the conjugate
            c = PROBES[0] if sense > 0 else np.conj(PROBES[0])
            answers.append((plus[h] - minus[h]) / (2.0 * c))
        count = 2 * len(probed)
        points[h] = Point(
            speed,
            (vibration + count * mean) / (1 + count),
            answers,
            size(mean - vibration),
        )
    return points


def _is_trusted(point):
    """Whether the vibration and the answer stand out."""
    answer = max(map(size, point.answers)) * PROBE
    return min(size(point.vibration), answer) > 2.0 * point.doubt


def gain(fade, speed):
    if fade is None:
        return 1.0
    return min(1.0, max(0.0, (fade[1] - speed) / (fade[1] - fade[0])))


def _limited(c):
    return c if abs(c) <= MAX_CORRECTION else c / abs(c) * MAX_CORRECTION


def _least_squares(points, targets, turns, fade):
    """The shift of each motor that takes the targets away. A point counts by
    the square root of its vibration: between the fewest um and every speed
    equal."""
    rows, wanted = [], []
    for p, target in zip(points, targets):
        weight = size(p.vibration) ** -0.5
        rows.append(np.column_stack(p.answers) * weight * gain(fade, p.speed))
        wanted.append(-target * weight)
    # What the speeds cannot tell apart is shared by the motors
    values = np.linalg.lstsq(
        np.vstack(rows), np.concatenate(wanted), rcond=SAME_ANSWER
    )[0]
    return [complex(v if s > 0 else np.conj(v)) for v, s in zip(values, turns)]


def solve(points, turns, fade=None):
    """The correction of each motor. turns: as from senses()."""
    targets = [p.vibration for p in points]
    return [_limited(c) for c in _least_squares(points, targets, turns, fade)]


def _remaining(point, solution, turns):
    part = gain(solution.fade, point.speed)
    left = point.vibration
    for g, c, sense in zip(point.answers, solution.values, turns):
        left = left + part * g * (c if sense > 0 else np.conj(c))
    return size(left)


def _force(h, speed, um):
    """The acceleration that belongs to a motion, for comparisons."""
    return um * (h * speed) ** 2


def _harms(h, points, solution, turns):
    largest = max(_force(h, p.speed, size(p.vibration)) for p in points)
    return any(
        _force(
            h,
            p.speed,
            _remaining(p, solution, turns) - size(p.vibration) - 2.0 * p.doubt,
        )
        > CLEARLY * largest
        for p in points
        if gain(solution.fade, p.speed) > 0.0
    )


def _cost(points, solution, turns):
    return sum(
        _remaining(p, solution, turns) ** 2 / size(p.vibration) for p in points
    )


def _best_fade(h, points, turns):
    """The solution with a fade that leaves least and harms nowhere."""
    speeds = sorted(p.speed for p in points)
    if len(speeds) < 2:
        return None
    steps = np.geomspace(speeds[0], speeds[-1], 24)
    best = None
    for i, start in enumerate(steps):
        for end in steps[i + 2 :]:
            fade = (float(start), float(end))
            reached = [p for p in points if gain(fade, p.speed) > 0.0]
            if len(reached) < 2:
                continue
            solution = Solution(solve(reached, turns, fade), fade)
            if _harms(h, points, solution, turns):
                continue
            cost = _cost(points, solution, turns)
            if best is None or cost < best[0]:
                best = (cost, solution)
    return best


def fit(points, turns):
    """{harmonic: Solution} for one direction, without the harmonics that a
    correction does not help. points: {harmonic: [Point]}.

    One harmonic can fade out. If a correction would do harm at some speed
    without a fade, the harmonic that gains most among those gets it.
    Otherwise the one that gains most, or loses least if a fade is free: where
    a harmonic does not shake there is nothing to correct, and a speed that
    was not measured cannot get worse."""
    solutions, needed, offered = {}, [], []
    for h, measured in points.items():
        trusted = [p for p in measured if _is_trusted(p)]
        if not trusted:
            continue
        constant = Solution(solve(trusted, turns), None)
        cost = _cost(trusted, constant, turns)
        before = sum(size(p.vibration) for p in trusted)
        faded = _best_fade(h, trusted, turns)
        if not _harms(h, trusted, constant, turns):
            solutions[h] = constant
            if faded is not None and faded[0] - cost < FREE * before:
                offered.append((cost - faded[0], h, faded[1]))
        elif faded is not None:
            needed.append((before - faded[0], h, faded[1]))
    if needed or offered:
        _, h, solution = max(needed or offered, key=lambda f: f[0])
        solutions[h] = solution
    return dict(sorted(solutions.items()))


def why_left_out(points, solutions, turns):
    """{harmonic: why fit() did not correct it}"""
    reasons = {}
    for h, measured in points.items():
        if h in solutions:
            continue
        trusted = [p for p in measured if _is_trusted(p)]
        if not measured:
            reasons[h] = "beyond the accelerometer's range"
        elif not trusted:
            reasons[h] = "too small to measure"
        elif _best_fade(h, trusted, turns) is None:
            reasons[h] = "would make a speed worse"
        else:
            reasons[h] = "needs a fade, which another harmonic has"
    return reasons


def refine(points, rest, solutions, turns):
    """Correct what is left. rest: for each speed the sizes() measured with
    the solutions applied, in the order of the points."""
    refined = {}
    for h, solution in solutions.items():
        used = [
            (p, r[h])
            for p, r in zip(points[h], rest)
            if h in r and _is_trusted(p) and gain(solution.fade, p.speed) > 0.0
        ]
        if not used:
            refined[h] = solution
            continue
        change = _least_squares(*zip(*used), turns, solution.fade)
        values = [_limited(c + d) for c, d in zip(solution.values, change)]
        refined[h] = Solution(values, solution.fade)
    return refined


def total(surveys):
    """The vibration of all harmonics together, over all speeds in um."""
    parts = []
    for curves in surveys:
        parts.append(
            sum(
                np.mean(_at(curve, _grid([curve])) ** 2)
                for curve in curves.values()
            )
        )
    return float(np.sqrt(np.mean(parts)))


def helps(h, before, again, after, fade=None):
    """Whether a harmonic is clearly smaller in total over the speeds at which
    its correction acts, and seriously larger at none of them. Compared as
    acceleration, else the large motion at low speeds decides. before, again:
    curves of two sweeps without a correction, after: of one with it."""
    grid = _grid([before, again, after])
    if fade is not None:
        grid = grid[grid < fade[1]]
        if not len(grid):
            return False
    one, two, now = (_at(c, grid) for c in (before, again, after))
    force = _force(h, grid, 1.0)
    now = now * force
    old = (one + two) / 2.0 * force
    differ = np.abs(one - two) * force
    if (now > old + 2.0 * differ + SERIOUSLY * old.max()).any():
        return False
    spread = np.sqrt(np.mean(differ**2))
    return bool(
        np.sqrt(np.mean(now**2)) < np.sqrt(np.mean(old**2)) - 2.0 * spread
    )
