# Run Kalico without a printer and follow its phase-stepped motors through
# the messages it would send
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import bisect
import subprocess
import sys
from dataclasses import dataclass, field

from phase_math_reference import eval_segment

from klippy import msgproto
from klippy.extras.phase_math import Q8

STEPPERS = ("stepper_x", "stepper_y")
# Of the test configs: 16 microsteps, and 40 mm for 200 full steps
UNITS_PER_STEP = 16
MM_PER_UNIT = 40.0 / (200 * 256)
TICK_RATE = 50000
# The firmware's PHASE_STOP_VELOCITY
STOP_VELOCITY = 64
GCONF, IHOLD_IRUN = 0x00, 0x10
# A thread writes the messages. On a board each waits for its time, in the
# file they can overtake each other, and Kalico exits without the last ones.
# So write all there is before and after a command without a time, and before
# the exit.
LAUNCHER = """
import re, runpy, time
from klippy.serialhdl import SerialReader

def write_all(self):
    while re.search("(ready|upcoming)_bytes=[1-9]", self.stats(0.0)):
        time.sleep(0.0005)

raw_send, disconnect = SerialReader.raw_send, SerialReader.disconnect

def ordered_send(self, cmd, minclock, reqclock, cmd_queue):
    if not reqclock:
        write_all(self)
    raw_send(self, cmd, minclock, reqclock, cmd_queue)
    if not reqclock:
        write_all(self)

def ordered_disconnect(self):
    write_all(self)
    disconnect(self)

SerialReader.raw_send = ordered_send
SerialReader.disconnect = ordered_disconnect
"""
START = 'runpy.run_module("klippy", run_name="__main__")\n'


@dataclass
class Stay:
    """One time in phase mode."""

    start: int
    segments: list = field(default_factory=list)

    def travel(self):
        """The way moved, in mm."""
        ways = [_position(s, s[1]) - _position(s, 0) for s in self.segments]
        return sum(map(abs, ways)) * MM_PER_UNIT


@dataclass
class Motor:
    # (clock, position): the way the driver counts the steps, in phase units
    steps: list = field(default_factory=lambda: [(0, 0)])
    stays: list = field(default_factory=list)
    in_phase: bool = False
    # Every correction it got: (tables, fades), for a rising and a falling
    # phase
    corrections: list = field(default_factory=list)
    upload: list = field(default_factory=list)
    # The driver takes the coil currents from the micro-controller
    direct: bool = False
    hold: int = 0
    run: int = 0

    def travel(self):
        return sum(stay.travel() for stay in self.stays)


def _signed(v):
    return v - (1 << 32) if v >= 1 << 31 else v


def _position(segment, ticks):
    return _signed(eval_segment(segment, ticks)) / Q8


def _messages(dictionary, data):
    parser = msgproto.MessageParser()
    parser.process_identify(dictionary, decompress=False)
    while data:
        size = parser.check_packet(data)
        assert size > 0
        end, pos = size - msgproto.MESSAGE_TRAILER_SIZE, 2
        while pos < end:
            msgid, _ = parser.msgid_parser.parse(data, pos)
            message = parser.messages_by_id[msgid]
            params, pos = message.parse(data, pos)
            yield message.name, params
        data = data[size:]


def _unwrap(clock, motor, sent):
    """The full time of a 32-bit clock: the closest to the last step sent
    before the message and the first one sent after it."""
    near = [motor.steps[i][0] for i in (sent - 1, sent) if i < len(motor.steps)]
    half = 1 << 31
    away = [(clock - n + half) % (1 << 32) - half for n in near]
    return min(zip(away, near), key=lambda x: abs(x[0]))


def _follow(messages):
    motors = {}
    steps, phases, drivers = {}, {}, {}
    names = {
        "config_stepper": iter(STEPPERS),
        "config_phase_stepper": iter(STEPPERS),
    }
    pending, buses, rate = [], set(), None
    clocks, ways = {}, {}
    for name, params in messages:
        oid = params.get("oid")
        if name in names:
            stepper = next(names[name], None)
            if stepper is None:
                continue
            motor = motors.setdefault(stepper, Motor())
            if name == "config_stepper":
                steps[oid] = motor
                clocks[oid] = 0
            else:
                assert params["spi_oid"] in buses, "configured before its bus"
                assert rate == TICK_RATE
                phases[oid] = motor
                drivers[params["spi_oid"]] = motor
        elif name == "spi_set_bus":
            buses.add(oid)
        elif name == "phase_stepping_set_rate":
            rate = params["rate"]
        elif name == "set_next_step_dir" and oid in steps:
            # The driver counts down while DIR is high
            ways[oid] = -UNITS_PER_STEP if params["dir"] else UNITS_PER_STEP
        elif name == "queue_step" and oid in steps:
            motor, interval = steps[oid], params["interval"]
            for _ in range(params["count"]):
                clocks[oid] += interval
                interval += params["add"]
                position = motor.steps[-1][1] + ways[oid]
                motor.steps.append((clocks[oid], position))
        elif name == "spi_send" and oid in drivers:
            _write_register(drivers[oid], params["data"])
        elif name == "phase_stepper_start":
            motor = phases[oid]
            assert not motor.in_phase
            assert not motor.direct, "the coils follow old values"
            assert motor.hold == motor.run
            motor.in_phase = True
            motor.stays.append(Stay(_signed(params["pos"]) / Q8))
        elif name == "phase_stepper_stop" and phases[oid].stays:
            motor = phases[oid]
            assert motor.in_phase and motor.direct
            motor.in_phase = False
        elif name == "phase_stepper_set_correction":
            phases[oid].upload.append(params["data"])
        elif name == "phase_stepper_set_fade":
            motor = phases[oid]
            motor.upload.append(tuple(params.values()))
            # The fade for a falling phase is the last part
            if params["dir"]:
                motor.corrections.append(motor.upload)
                motor.upload = []
        elif name == "queue_phase_segment":
            motor = phases[oid]
            assert motor.in_phase
            pending.append((motor, motor.stays[-1], len(motor.steps), params))
    # The full time of a clock may need steps that are sent after it
    for motor, stay, sent, params in pending:
        away, near = _unwrap(params["clock"], motor, sent)
        clock = near + away
        fields = ("duration", "inv", "shift", "p0", "c1", "c2")
        stay.segments.append((clock, *(params[f] for f in fields)))
    return motors


def _write_register(motor, data):
    register, value = data[0], int.from_bytes(data[1:], "big")
    if register == 0x80 | GCONF:
        motor.direct = bool(value >> 16 & 1)
        assert motor.direct == motor.in_phase
    elif register == 0x80 | IHOLD_IRUN:
        motor.hold, motor.run = value & 0x1F, value >> 8 & 0x1F
        assert motor.in_phase or not motor.direct


def launch(config, gcode, dictionary, folder, setup=""):
    """Run a G-code script. setup is Python to run in Kalico first. Returns
    whether it succeeded and the log."""
    for name, text in (("printer.cfg", config), ("test.gcode", gcode + "\n")):
        (folder / name).write_text(text)
    result = subprocess.run(
        [sys.executable, "-c", LAUNCHER + setup + START]
        + [str(folder / "printer.cfg"), "-i", str(folder / "test.gcode")]
        + ["-o", str(folder / "output"), "-l", str(folder / "log")]
        + ["-d", str(dictionary)],
        timeout=120,
    )
    return result.returncode == 0, (folder / "log").read_text()


def motors_after(dictionary, folder):
    """{stepper name: Motor} from the messages of the last run."""
    data = (folder / "output").read_bytes()
    return _follow(_messages(dictionary.read_bytes(), data))


def check(motor):
    """What holds for every motor in every run."""
    clocks = [clock for clock, _ in motor.steps]

    def step_position(clock):
        return motor.steps[bisect.bisect_right(clocks, clock) - 1][1]

    if not motor.in_phase:
        assert not motor.direct
        assert motor.hold < motor.run, "the hold current is not restored"
    for stay in motor.stays:
        # Nothing answers without a board, so the driver's counter reads 0
        assert abs(stay.start - round(stay.start / 1024) * 1024) < 1.0
        if not stay.segments:
            continue
        stepped = step_position(stay.segments[0][0] - 1)
        end, position, velocity = 0, stay.start, 0
        rests = True
        for segment in stay.segments:
            clock, duration, _, _, _, c1, c2 = segment
            assert clock >= end
            assert clock == end or abs(velocity) <= STOP_VELOCITY
            assert abs(_position(segment, 0) - position) < 1.0 / 16
            # Standing still takes one segment at most, however long
            assert c1 or c2 or not rests
            rests = not c1 and not c2
            for i in range(9):
                ticks = duration * i // 8
                way = step_position(clock + ticks) - stepped
                off = _position(segment, ticks) - stay.start - way
                assert abs(off) <= UNITS_PER_STEP
            end, position = clock + duration, _position(segment, duration)
            velocity = c1 + 2 * c2
