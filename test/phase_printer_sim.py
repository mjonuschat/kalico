# A printer with known motor errors, for tests of the phase calibration
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath
import math

import numpy as np

from klippy.extras import phase_calibrate_math as pc

UNITS = 1024
TURN = 2.0 * math.pi / UNITS
G = 9806.65

# samples per second, step and noise in mg
BEACON = (3322, 0.5, 1.0)
ADXL345 = (3200, 3.9, 16.0)
LIS2DW = (1600, 1.95, 4.5)


class Motor:
    """errors: {harmonic: complex shift in radians, as corrections are}."""

    def __init__(self, errors, sense=1, offset=0.0, felt=lambda hz: 1.0):
        self.errors, self.sense, self.offset = errors, sense, offset
        # How the head feels this motor compared with the first
        self.felt = felt
        self.correction = None


def to_complex(size, angle):
    """The inverse of pc.to_term()"""
    return -1j * size * cmath.exp(1j * angle)


def term_gain(term, speed):
    if term.fade is None:
        return np.ones_like(speed)
    start, end = term.fade
    return np.clip((end - speed) / (end - start), 0.0, 1.0)


class Printer:
    """turning: {harmonic: radians by which the error turns per cycle per
    second}. A correction that fits at one speed is then wrong at another."""

    def __init__(self, motors, frames=(100.0,), chip=BEACON, turning=None):
        self.motors, self.frames, self.chip = motors, frames, chip
        self.turning = turning or {}
        self.rng = np.random.default_rng(1)
        self.count = 0

    def answer(self, hz):
        """um of the head per radian of shift."""
        total = 0.0
        for frame in self.frames:
            r = hz / frame
            total = total + 1.0 / (1.0 - r**2 + 0.12j * r)
        return 127.0 * total / len(self.frames)

    def _record(self, cycles, speed, times, direction):
        accel = np.zeros((len(times), 3))
        phases = []
        for motor in self.motors:
            sense = motor.sense * direction
            phase = motor.offset + sense * cycles * UNITS
            phases.append(phase)
            terms = []
            if motor.correction is not None:
                terms = (
                    motor.correction.rising
                    if sense > 0
                    else motor.correction.falling
                )
            for h, error in motor.errors.items():
                turn = self.turning.get(h, 0.0) * sense
                shift = error * np.exp(1j * turn * speed)
                for t in terms:
                    if t.h == h:
                        c = to_complex(t.size, t.angle)
                        shift = shift + c * term_gain(t, speed)
                hz = h * speed
                gain = self.answer(hz) * motor.felt(hz)
                # The printer's answer is real in time
                gain = gain if sense > 0 else np.conj(gain)
                wave = (gain * shift * np.exp(1j * h * TURN * phase)).real
                accel[:, 1] -= (2.0 * math.pi * hz) ** 2 / 1000.0 * wave
        accel[:, 0] = 0.3 * accel[:, 1]
        rate, step, noise = self.chip
        accel += self.rng.normal(0.0, noise / 1000.0 * G, accel.shape)
        accel += [100.0, -50.0, G]
        unit = step / 1000.0 * G
        self.count += 1
        return pc.Recording(times, np.round(accel / unit) * unit, phases)

    def steady(self, speed, direction, seconds=3.0):
        t = np.arange(0.0, seconds, 1.0 / self.chip[0])
        return self._record(speed * t, np.full_like(t, speed), t, direction)

    def sweep(self, top, direction, cycles=500.0):
        half = cycles / top
        t = np.arange(0.0, 2.0 * half, 1.0 / self.chip[0])
        a = top / half
        speed = np.where(t < half, a * t, 2.0 * top - a * t)
        done = np.where(
            t < half, a * t**2 / 2, cycles - a * (2 * half - t) ** 2 / 2
        )
        return self._record(done, np.maximum(speed, 1e-6), t, direction)


def error(size, angle):
    return size * cmath.exp(1j * angle)


ERRORS = (
    {1: error(0.015, 0.4), 2: error(0.03, 2.0), 4: error(0.03, 1.2)},
    {1: error(0.012, -2.5), 2: error(0.04, 1.0), 4: error(0.01, 0.3)},
)


def farther(hz):
    """How the head feels the second motor compared with the first."""
    return 0.8 * np.exp(0.02j * np.asarray(hz))
