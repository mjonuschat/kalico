# Phase stepping calibration: measure and correct the errors of the motors
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import contextlib
import importlib
import json
import logging
import math
import time
from collections import namedtuple

from klippy.kinematics.cartesian import CartKinematics
from klippy.kinematics.corexy import CoreXYKinematics

from . import shaper_calibrate
from .phase_math import Correction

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


def _plain(value):
    """For json: complex numbers and arrays."""
    if isinstance(value, complex):
        return [value.real, value.imag]
    return value.tolist()


@contextlib.contextmanager
def restored_on_failure(motors):
    """On any error the corrections of the motors are as they were."""
    states = [motor.get_correction_state() for motor in motors]
    try:
        yield
    except BaseException:
        for motor, state in zip(motors, states):
            try:
                motor.set_correction(*state)
            except Exception:
                # After a shutdown nothing can be sent, and the next start
                # sends the correction again
                logging.exception(
                    "phase calibration: could not restore %s",
                    motor.stepper_name,
                )
        raise


class BeltCalibration:
    def __init__(self, printer, belt, recorder, background, info, count):
        self.printer, self.belt, self.recorder = printer, belt, recorder
        # Runs a calculation without holding up Kalico
        self.background = background
        self.info = info
        # Which belt this is, such as 1/2
        self.count = count
        self.math = recorder.math
        # Per direction, for each motor whether its phase rises
        self.rising = {}
        self.turns = {}

    def _apply(self, corrections):
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.wait_moves()
        for motor, correction in zip(self.belt.motors, corrections):
            motor.set_correction(correction)
        toolhead.dwell(0.1)

    def _nothing(self):
        return [None] * len(self.belt.motors)

    def _sweeps(self):
        """{direction: survey}"""
        runs = {1: [], -1: []}
        for top in self.recorder.tops():
            for direction in runs:
                runs[direction].append(self.recorder.sweep(top, direction))
        return {
            d: self.background(self.math.survey, (r, LOWEST))
            for d, r in runs.items()
        }

    def _probe(self, speed):
        """{direction: {harmonic: Point}}"""
        plain, probes = {}, {1: [], -1: []}
        self._apply(self._nothing())
        for d in probes:
            plain[d] = self.recorder.steady(speed, d)
            ends = [phase[-1] - phase[0] for phase in plain[d].phases]
            self.rising[d] = [end > 0.0 for end in ends]
            self.turns[d] = self.math.senses(plain[d])
        for i in range(len(self.belt.motors)):
            runs = {1: [], -1: []}
            for c in self.math.PROBES:
                terms = [self.math.to_term(h, c) for h in self.math.HARMONICS]
                corrections = self._nothing()
                corrections[i] = Correction(terms, terms)
                self._apply(corrections)
                for d in runs:
                    runs[d].append(self.recorder.steady(speed, d))
            for d in runs:
                probes[d].append(runs[d])
        return {
            d: self.background(self.math.identify, (plain[d], probes[d]))
            for d in probes
        }

    def _progress(self, message):
        self.info("%s belt (%s): %s" % (self.belt.name, self.count, message))

    def _corrections(self, solutions):
        """One Correction per motor. solutions: {direction: {harmonic:
        Solution}}"""
        result = []
        for i in range(len(self.belt.motors)):
            terms = {True: [], False: []}
            for d, found in solutions.items():
                for h, solution in found.items():
                    fade = solution.fade and tuple(
                        v * self.belt.cycle for v in solution.fade
                    )
                    terms[self.rising[d][i]].append(
                        self.math.to_term(h, solution.values[i], fade)
                    )
            correction = Correction(terms[True], terms[False])
            result.append(correction if any(correction) else None)
        return result

    def run(self):
        """Calibrate and leave the correction applied."""
        calc = self.math
        self._apply(self._nothing())
        self._progress("finding the speeds that shake most")
        first, second = self._sweeps(), self._sweeps()
        speeds = self.background(
            calc.pick_speeds,
            (
                [[first[d], second[d]] for d in (1, -1)],
                LOWEST,
                self.recorder.highest,
            ),
        )
        points = {d: {h: [] for h in calc.HARMONICS} for d in (1, -1)}
        for i, speed in enumerate(speeds):
            # The speed of the toolhead, not of the motor
            self._progress(
                "measuring at %.0f mm/s (%d of %d)"
                % (
                    speed * self.belt.cycle / self.belt.ratio,
                    i + 1,
                    len(speeds),
                )
            )
            for d, found in self._probe(speed).items():
                for h, point in found.items():
                    points[d][h].append(point)
        solutions = {
            d: self.background(calc.fit, (points[d], self.turns[d]))
            for d in points
        }
        left_out = {
            d: self.background(
                calc.why_left_out, (points[d], solutions[d], self.turns[d])
            )
            for d in points
        }
        fitted = solutions
        self._progress("refining")
        self._apply(self._corrections(solutions))
        rest = {1: [], -1: []}
        for speed in speeds:
            for d in rest:
                recording = self.recorder.steady(speed, d)
                rest[d].append(self.background(calc.sizes, (recording,)))
        solutions = {
            d: self.background(
                calc.refine, (points[d], rest[d], solutions[d], self.turns[d])
            )
            for d in points
        }
        self._apply(self._corrections(solutions))
        self._progress("checking")
        after = self._sweeps()
        # The check puts the curves from before where it drops a harmonic
        measured_after = {d: dict(curves) for d, curves in after.items()}
        self._drop_what_does_not_help(solutions, first, second, after, left_out)
        self._report(solutions, left_out, first, second, after)
        self._save(
            cycle=self.belt.cycle,
            rising=self.rising,
            turns=self.turns,
            points=points,
            rest=rest,
            fitted=fitted,
            solutions=solutions,
            left_out=left_out,
            first=first,
            second=second,
            after=measured_after,
        )
        return solutions

    def _drop_what_does_not_help(
        self, solutions, first, second, after, left_out
    ):
        dropped = False
        for d, found in solutions.items():
            for h in list(found):
                if h in after[d] and self.math.helps(
                    h, first[d][h], second[d][h], after[d][h], found[h].fade
                ):
                    continue
                dropped = True
                del found[h]
                left_out[d][h] = "no gain in the check"
                # What it did is undone
                after[d][h] = first[d][h]
        if dropped:
            self._apply(self._corrections(solutions))

    def _state(self, solution, reason):
        if solution is None:
            return "left out (%s)" % (reason,)
        if solution.fade is None:
            return "on"
        # As saved. The head is as fast as the belt only in some directions.
        start, end = (v * self.belt.cycle for v in solution.fade)
        return "fades out from %.0f to %.0f mm/s of belt speed" % (start, end)

    def _report(self, solutions, left_out, first, second, after):
        # Rising first, as seen by the first motor
        order = sorted(solutions, key=lambda d: not self.rising[d][0])
        for h in self.math.HARMONICS:
            states = [
                "%s %s"
                % (
                    "rising" if self.rising[d][0] else "falling",
                    self._state(solutions[d].get(h), left_out[d].get(h)),
                )
                for d in order
            ]
            self.info(
                "%s belt H%d: %s" % (self.belt.name, h, ", ".join(states))
            )
        if not any(solutions.values()):
            self.info("%s belt: nothing to correct" % (self.belt.name,))
            return
        before = self.math.total([first[1], second[1], first[-1], second[-1]])
        now = self.math.total([after[1], after[-1]])
        self.info(
            "%s belt: %.2f -> %.2f um (%.0f %% less)"
            % (self.belt.name, before, now, 100.0 * (1.0 - now / before))
        )

    def _save(self, **measurements):
        """To judge the measurements again without measuring."""
        path = "/tmp/phase_calibration_%s_%s.json" % (
            self.belt.name.lower(),
            time.strftime("%Y%m%d_%H%M%S"),
        )
        with open(path, "w") as f:
            json.dump(measurements, f, default=_plain)
        self.info("%s belt: measurements saved to %s" % (self.belt.name, path))


class PhaseSteppingCalibrate:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.printer.lookup_object("gcode").register_command(
            "PHASE_STEPPING_CALIBRATE",
            self.cmd_PHASE_STEPPING_CALIBRATE,
            desc=self.cmd_PHASE_STEPPING_CALIBRATE_help,
        )

    def _chips(self, tester, belt):
        """The accelerometers that feel the belt."""
        axes = [a for a, part in zip("xy", belt.direction) if part]
        return [
            chip
            for chip_axis, chip in tester.accel_chips
            if any(axis in chip_axis for axis in axes)
        ]

    def _check(self, gcmd, belts):
        toolhead = self.printer.lookup_object("toolhead")
        eventtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_status(eventtime)["homed_axes"]
        if not {"x", "y", "z"} <= set(homed):
            raise gcmd.error("Must home all axes first")
        for belt in belts:
            for motor in belt.motors:
                if motor.mode != "phase":
                    raise gcmd.error(
                        "Stepper %s is not in phase stepping mode"
                        % (motor.stepper_name,)
                    )

    cmd_PHASE_STEPPING_CALIBRATE_help = (
        "Measure and correct the errors of the phase-stepped X/Y motors"
    )

    def cmd_PHASE_STEPPING_CALIBRATE(self, gcmd):
        # Complains if numpy is missing
        helper = shaper_calibrate.ShaperCalibrate(self.printer)
        tester = self.printer.lookup_object("resonance_tester", None)
        if tester is None:
            raise gcmd.error("Phase calibration needs [resonance_tester]")
        belts = find_belts(self.printer)
        self._check(gcmd, belts)
        recorders = [
            Recorder(
                self.printer,
                belt,
                self._chips(tester, belt),
            )
            for belt in belts
        ]
        with restored_on_failure([m for b in belts for m in b.motors]):
            for i, (belt, recorder) in enumerate(zip(belts, recorders)):
                BeltCalibration(
                    self.printer,
                    belt,
                    recorder,
                    helper.background_process_exec,
                    gcmd.respond_info,
                    "%d/%d" % (i + 1, len(belts)),
                ).run()
        configfile = self.printer.lookup_object("configfile")
        for belt in belts:
            for motor in belt.motors:
                motor.save_correction(configfile)
        gcmd.respond_info(
            "The SAVE_CONFIG command will update the printer config file\n"
            "with these corrections and restart the printer."
        )


def load_config(config):
    return PhaseSteppingCalibrate(config)
