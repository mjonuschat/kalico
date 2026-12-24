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


######################################################################
# In a real Kalico run: the accelerometer feels the motors' errors
######################################################################

ERRORS = (
    {1: error(0.015, 0.4), 2: error(0.03, 2.0), 4: error(0.03, 1.2)},
    {1: error(0.012, -2.5), 2: error(0.04, 1.0), 4: error(0.01, 0.3)},
)


def known_errors(number, falling):
    """The errors of a motor: others while its phase falls."""
    turn = cmath.exp(1j) if falling else 1.0
    return {h: turn * e for h, e in ERRORS[number].items()}


def farther(hz):
    """How the head feels the second motor compared with the first."""
    return 0.8 * np.exp(0.02j * np.asarray(hz))


class Accelerometer:
    """Replaces [adxl345]. Feels the belt that a move turns."""

    fails_on, scale = None, 1.0

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = "adxl345"
        self.limits = None
        self.sim = Printer([], frames=(68.0, 98.0), chip=LIS2DW)

    def start_internal_client(self):
        toolhead = self.printer.lookup_object("toolhead")
        status = toolhead.get_status(0.0)
        limits = status["max_accel"], status["minimum_cruise_ratio"]
        self.limits = self.limits or limits
        assert limits == self.limits, "not restored after the last move"
        self.start = toolhead.get_last_move_time()
        return self

    def finish_measurements(self):
        toolhead = self.printer.lookup_object("toolhead")
        self.end = toolhead.get_last_move_time()
        toolhead.wait_moves()

    def _way(self):
        """Times, positions along the moves in mm, and the moves' ends."""
        trapq = self.printer.lookup_object("motion_report").dtrapqs["toolhead"]
        moves, _memory = trapq.extract_trapq(self.start, self.end)
        moves = [m for m in moves if m.accel or m.start_v]
        times = np.arange(self.start, self.end, 1.0 / self.sim.chip[0])
        way, speed = np.zeros_like(times), np.zeros_like(times)
        done = 0.0
        for m in moves:
            t = np.clip(times - m.print_time, 0.0, m.move_t)
            way += (m.start_v + 0.5 * m.accel * t) * t
            inside = (times >= m.print_time) & (t < m.move_t)
            speed[inside] = m.start_v + m.accel * t[inside]
            done += (m.start_v + 0.5 * m.accel * m.move_t) * m.move_t
        first = moves[0]
        start = (first.start_x, first.start_y, first.start_z)
        end = [
            p + r * done
            for p, r in zip(start, (first.x_r, first.y_r, first.z_r))
        ]
        return times, way / done, speed / done, start, end

    def _check_room(self, *points):
        """The head stays in the middle half of the bed."""
        toolhead = self.printer.lookup_object("toolhead")
        status = toolhead.get_status(0.0)
        ends = zip(status["axis_minimum"], status["axis_maximum"])
        for axis, (low, high) in enumerate(list(ends)[:2]):
            for point in points:
                part = (point[axis] - low) / (high - low)
                assert 0.249 < part < 0.751, points

    def get_samples(self):
        times, part, speed, start, end = self._way()
        self._check_room(start, end)
        motors, cycles = [], 0.0
        for _, ps in self.printer.lookup_objects("phase_stepping"):
            first, last = ps.phase_at(start), ps.phase_at(end)
            if abs(last - first) < 1.0:
                continue
            if ps.stepper_name == self.fails_on:
                raise self.printer.command_error("The accelerometer failed")
            cycles = abs(last - first) / UNITS
            number = len(motors)
            errors = known_errors(number, last < first)
            motor = Motor(
                {h: self.scale * e for h, e in errors.items()},
                sense=1 if last > first else -1,
                offset=first,
                felt=farther if number else (lambda hz: 1.0),
            )
            correction, on = ps.get_correction_state()
            if correction is not None and on:
                per_cycle = 1.0 / ps.get_cycle_length()
                motor.correction = type(correction)(
                    *(
                        [
                            t._replace(
                                fade=t.fade
                                and tuple(v * per_cycle for v in t.fade)
                            )
                            for t in terms
                        ]
                        for terms in correction
                    )
                )
            motors.append(motor)
        self.sim.motors = motors
        speed = np.maximum(speed * cycles, 1e-6)
        accel = self.sim._record(part * cycles, speed, times, 1).accel
        # Something else shakes the head before and after the move
        accel[(part <= 0.0) | (part >= 1.0)] += 1e6
        return np.column_stack([times, accel])


def install(fails_on=None, scale=1.0):
    from klippy.extras import adxl345

    Accelerometer.fails_on, Accelerometer.scale = fails_on, scale
    adxl345.load_config = Accelerometer
