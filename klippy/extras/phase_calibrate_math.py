# Phase stepping calibration: from recordings to corrections
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Speeds are in electrical cycles per second and sizes in um, so nothing here
# depends on the motor or the belt. The harmonic h of a motor shakes at h
# times the speed.
import math
from collections import namedtuple

import numpy as np

from .phase_math import PHASE_UNITS

HARMONICS = (1, 2, 4)
# Part of the accelerometer's sample rate up to which it is trusted
USABLE_BAND = 3.0 / 8.0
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
