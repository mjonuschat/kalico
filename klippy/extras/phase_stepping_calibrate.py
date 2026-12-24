# Phase stepping calibration: record the vibration of a belt
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib
import math
from collections import namedtuple

from klippy.kinematics.cartesian import CartKinematics
from klippy.kinematics.corexy import CoreXYKinematics

# Lowest speed, in electrical cycles per second
LOWEST = 12.5
# Top speeds of the sweeps: each lower than the last by this factor, down to
# one that is slow enough for the lowest speeds
SWEEP_STEP = 3.2
SLOW_SWEEP = 10.0 * LOWEST
# The head stays within this part of each axis, around the middle
USED_PART = 0.5
# Longest way of a motor in mm
LONGEST = 600.0
# Shortest way of a motor that is of use
SHORTEST = 60.0
# Seconds measured at constant speed, at best and at least
MEASURE_TIME = 3.0
MIN_MEASURE_TIME = 0.3
# Seconds for the vibration of the acceleration to die out
SETTLE_TIME, MIN_SETTLE_TIME = 0.5, 0.1
# Left out at the end of the constant speed
END_TIME = 0.05
TRAVEL_SPEED = 100.0
MEASURE_Z = 20.0

# direction: unit vector of a head move that turns only this belt. ratio: how
# much faster the belt runs than the head. cycle: mm of belt for one
# electrical cycle.
Belt = namedtuple("Belt", "name motors direction ratio cycle")
Move = namedtuple("Move", "print_time move_t start_v accel")


def find_belts(printer):
    """The belts of the phase-stepped X/Y motors."""
    error = printer.command_error
    kin = printer.lookup_object("toolhead").get_kinematics()
    if isinstance(kin, CoreXYKinematics):
        part = math.sqrt(0.5)
        layout = (
            ("X", (part, part), math.sqrt(2.0)),
            ("Y", (part, -part), math.sqrt(2.0)),
        )
    elif isinstance(kin, CartKinematics):
        layout = (("X", (1.0, 0.0), 1.0), ("Y", (0.0, 1.0), 1.0))
    else:
        raise error("Phase calibration needs cartesian or corexy kinematics")
    known = {
        peer.stepper_name: peer
        for _, peer in printer.lookup_objects("phase_stepping")
    }
    belts = []
    for rail, (name, direction, ratio) in zip(kin.rails, layout):
        names = [s.get_name() for s in rail.get_steppers()]
        missing = [n for n in names if n not in known]
        if len(missing) == len(names):
            continue
        if missing:
            raise error(
                "All motors of a belt need a [phase_stepping] section: %s has"
                " none" % (", ".join(missing),)
            )
        motors = [known[n] for n in names]
        cycles = [m.get_cycle_length() for m in motors]
        if max(cycles) - min(cycles) > 1e-6:
            raise error(
                "The motors of the %s belt have different full steps" % (name,)
            )
        belts.append(Belt(name, motors, direction, ratio, cycles[0]))
    if not belts:
        raise error("There is no phase-stepped X or Y motor")
    return belts


def _path_done(moves, times):
    """How far along the moves, in mm, each time is."""
    begins, total = [], 0.0
    for m in moves:
        begins.append(total)
        total += (m.start_v + 0.5 * m.accel * m.move_t) * m.move_t
    done, i = [], 0
    for t in times:
        while i + 1 < len(moves) and t >= moves[i + 1].print_time:
            i += 1
        m = moves[i]
        dt = min(max(t - m.print_time, 0.0), m.move_t)
        done.append(begins[i] + (m.start_v + 0.5 * m.accel * dt) * dt)
    return done, total


class Recorder:
    """Moves one belt and records the vibration. Speeds are in cycles per
    second, directions 1 or -1."""

    def __init__(self, printer, belt, chips):
        self.printer, self.belt = printer, belt
        self.chips = chips
        self.math = importlib.import_module(
            ".phase_calibrate_math", __package__
        )
        self.toolhead = printer.lookup_object("toolhead")
        status = self.toolhead.get_status(printer.get_reactor().monotonic())
        self.accel = status["max_accel"] * belt.ratio
        self.max_accel = status["max_accel"]
        self.cruise_ratio = status["minimum_cruise_ratio"]
        # The middle leaves the most room
        self.point = tuple(
            (low + high) / 2.0
            for low, high in zip(
                status["axis_minimum"][:2], status["axis_maximum"][:2]
            )
        ) + (MEASURE_Z,)
        self.longest = self._room(status) * belt.ratio
        self.highest = self._highest(status["max_velocity"] * belt.ratio)

    def _room(self, status):
        """Longest head move around the middle."""
        half = LONGEST / self.belt.ratio / 2.0
        limits = zip(
            self.belt.direction,
            status["axis_minimum"],
            status["axis_maximum"],
        )
        for part, low, high in limits:
            if part:
                space = USED_PART * (high - low) / 2.0
                half = min(half, space / abs(part))
        if 2.0 * half * self.belt.ratio < SHORTEST:
            raise self.printer.command_error(
                "Not enough room to calibrate the %s belt" % (self.belt.name,)
            )
        return 2.0 * half

    def _highest(self, max_velocity):
        """The highest speed that leaves enough time to measure."""
        fixed = MIN_MEASURE_TIME + MIN_SETTLE_TIME + END_TIME
        # longest = v * fixed + v^2 / accel
        half = fixed * self.accel / 2.0
        reachable = math.sqrt(half**2 + self.longest * self.accel) - half
        return min(max_velocity, reachable) / self.belt.cycle

    def tops(self):
        """Top speeds of the sweeps."""
        tops = [self.highest]
        while tops[-1] > SLOW_SWEEP:
            tops.append(tops[-1] / SWEEP_STEP)
        return tops

    def _ends(self, travel, direction):
        half = direction * travel / self.belt.ratio / 2.0
        x, y, z = self.point
        dx, dy = (half * part for part in self.belt.direction)
        return (x - dx, y - dy, z), (x + dx, y + dy, z)

    def _record(self, travel, direction, speed, accel=None):
        """Samples, moves and the head's ends of one move of the belt."""
        toolhead = self.toolhead
        start, end = self._ends(travel, direction)
        toolhead.manual_move(start, TRAVEL_SPEED)
        toolhead.dwell(0.1)
        clients = [chip.start_internal_client() for chip in self.chips]
        begin_time = toolhead.get_last_move_time()
        # Without the minimum cruise ratio the move reaches its speed
        toolhead.set_max_velocities(
            None, (accel or self.accel) / self.belt.ratio, None, 0.0
        )
        try:
            toolhead.manual_move(end, speed / self.belt.ratio)
            toolhead.dwell(0.1)
        finally:
            toolhead.set_max_velocities(
                None, self.max_accel, None, self.cruise_ratio
            )
            for client in clients:
                client.finish_measurements()
        trapq = self.printer.lookup_object("motion_report").dtrapqs["toolhead"]
        # The moves are valid only as long as the C data is referenced
        found, _cdata = trapq.extract_trapq(
            begin_time, toolhead.get_last_move_time()
        )
        moves = [
            Move(m.print_time, m.move_t, m.start_v, m.accel)
            for m in found
            if m.accel or m.start_v > 0.0
        ]
        if not moves:
            raise self.printer.command_error("The motion was not recorded")
        return clients, moves, (start, end)

    def _recording(self, clients, moves, ends, begin, stop):
        np = self.math.np
        times, columns = None, []
        for client in clients:
            samples = np.array(
                [tuple(s)[:4] for s in client.get_samples()], dtype=float
            )
            if len(samples):
                keep = (samples[:, 0] >= begin) & (samples[:, 0] <= stop)
                samples = samples[keep]
            if len(samples) < 50:
                raise self.printer.command_error(
                    "The accelerometer measured no data"
                )
            if times is None:
                times = samples[:, 0]
            columns += [
                np.interp(times, samples[:, 0], samples[:, i])
                for i in (1, 2, 3)
            ]
        done, total = _path_done(moves, times)
        part = np.array(done) / total
        phases = []
        for motor in self.belt.motors:
            first, last = (motor.phase_at(end) for end in ends)
            phases.append(first + part * (last - first))
        return self.math.Recording(times, np.column_stack(columns), phases)

    def _timing(self, speed):
        """Way of the motor, seconds to settle and seconds to measure."""
        v = speed * self.belt.cycle
        ramps = v**2 / self.accel
        wanted = SETTLE_TIME + MEASURE_TIME + END_TIME
        travel = min(self.longest, v * wanted + ramps)
        cruise = (travel - ramps) / v
        settle = SETTLE_TIME
        if cruise < wanted - 1e-6:
            settle = min(settle, max(MIN_SETTLE_TIME, cruise - 1.0))
        return travel, settle, cruise - settle - END_TIME

    def steady(self, speed, direction):
        v = speed * self.belt.cycle
        travel, settle, _ = self._timing(speed)
        clients, moves, ends = self._record(travel, direction, v)
        steady = max(
            (m for m in moves if not m.accel),
            key=lambda m: m.move_t,
            default=None,
        )
        if steady is None or abs(steady.start_v * self.belt.ratio / v - 1) > (
            0.001
        ):
            raise self.printer.command_error(
                "The head did not reach %.0f mm/s" % (v / self.belt.ratio,)
            )
        begin = steady.print_time + settle
        stop = steady.print_time + steady.move_t - END_TIME
        return self._recording(clients, moves, ends, begin, stop)

    def sweep(self, top, direction):
        """Speed up slowly to the top speed and slow down again."""
        v = top * self.belt.cycle
        accel = min(v**2 / self.longest, self.accel)
        clients, moves, ends = self._record(
            self.longest, direction, 1.01 * v, accel
        )
        last = moves[-1]
        return self._recording(
            clients,
            moves,
            ends,
            moves[0].print_time,
            last.print_time + last.move_t,
        )
