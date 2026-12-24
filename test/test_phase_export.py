# Test the export of a stepper's motion as quadratic pieces
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
from collections import namedtuple

import pytest

from klippy import chelper
from klippy.extras import shaper_defs

ffi_main, ffi_lib = chelper.get_ffi()

Piece = namedtuple("Piece", "time duration p0 c1 c2")
# A part of a move: speed v0 to v1 along direction
Part = namedtuple("Part", "duration v0 v1 direction")

MAX_DURATION, MIN_DURATION = 0.1, 50e-6
TOLERANCE, CHECK_INTERVAL = 2e-4, 5e-4
PHASE_UNIT = 4 * TOLERANCE
START_X = 10.0
SLACK = 1e-9
SHAPERS = {s.name: s.init_func(40.0, 0.1) for s in shaper_defs.INPUT_SHAPERS}
X, Y = (1.0, 0.0), (0.0, 1.0)
# Used again by every call, as the host does
OUT = ffi_main.new("struct phase_export_seg[]", 4096)
NEXT_TIME = ffi_main.new("double *")
PARAMS = ffi_main.new(
    "struct phase_export_params *",
    [MAX_DURATION, MIN_DURATION, TOLERANCE, CHECK_INTERVAL],
)


def turn(degrees):
    a = math.radians(degrees)
    return math.cos(a), math.sin(a)


def move(direction=X):
    return [
        Part(0.02, 0.0, 100.0, direction),
        Part(0.2, 100.0, 100.0, direction),
        Part(0.02, 100.0, 0.0, direction),
    ]


MOTIONS = {
    "move": move(),
    "corner": [
        *move()[:2],
        Part(0.016, 100.0, 20.0, X),
        Part(0.016, 20.0, 100.0, Y),
        *move(Y)[1:],
    ],
    "arc": [Part(0.02, 100.0, 100.0, turn(2 * i)) for i in range(40)],
    "two-moves": [*move(), Part(0.3, 0.0, 0.0, X), *move()],
    # each shorter than the shortest piece
    "tiny-moves": [Part(20e-6, 100.0, 100.0, turn(i)) for i in range(200)],
    "tiny-end": [*move(), Part(30e-6, 100.0, 100.0, X)],
    "other-axis": move(Y),
}


class Motion:
    """A stepper that follows a motion, and an independent model of it."""

    def __init__(self, name, x=None, y=None, kind=b"x", start=1.0):
        self.start = self.end = start
        self.parts = []
        self.tq = ffi_main.gc(ffi_lib.trapq_alloc(), ffi_lib.trapq_free)
        pos = [START_X, 0.0]
        for part in MOTIONS.get(name, []):
            self._append(part, pos)
        self.kind = kind
        if kind == b"x":
            alloc = ffi_lib.cartesian_stepper_alloc
        else:
            alloc = ffi_lib.corexy_stepper_alloc
        self.plain = ffi_main.gc(alloc(kind), ffi_lib.free)
        ffi_lib.itersolve_set_trapq(self.plain, self.tq, 0.0125)
        self.sk = self.plain
        self.shapers = [SHAPERS.get(x), SHAPERS.get(y)]
        if x or y:
            self._shape()

    def _append(self, part, pos):
        duration, v0, v1, (rx, ry) = part
        if v0 or v1:
            accel = abs(v1 - v0) / duration
            times = [0.0, 0.0, 0.0]
            times[0 if v1 > v0 else 2 if v1 < v0 else 1] = duration
            ffi_lib.trapq_append(
                self.tq,
                *(self.end, *times, *pos, 0.0),
                *(rx, ry, 0.0, v0, max(v0, v1), accel),
            )
        self.parts.append((self.end, part))
        way = (v0 + v1) / 2.0 * duration
        pos[0] += rx * way
        pos[1] += ry * way
        self.end += duration

    def _shape(self):
        # as extras/input_shaper.py does
        self.sk = ffi_main.gc(ffi_lib.input_shaper_alloc(), ffi_lib.free)
        assert ffi_lib.input_shaper_set_sk(self.sk, self.plain) == 0
        ffi_lib.itersolve_set_trapq(self.sk, self.tq, 0.0125)
        for axis, pulses in zip((b"x", b"y"), self.shapers):
            if pulses:
                a, t = pulses
                assert not ffi_lib.input_shaper_set_shaper_params(
                    self.sk, axis, len(a), a, t
                )

    def _axis(self, axis, time):
        pos = 0.0
        for start, (duration, v0, v1, direction) in self.parts:
            t = min(max(time - start, 0.0), duration)
            pos += direction[axis] * (v0 + (v1 - v0) * t / duration / 2.0) * t
        return pos

    def model(self, time):
        """The position, calculated without the C code."""
        result = START_X
        signs = {b"x": (1, 0), b"+": (1, 1), b"-": (1, -1)}[self.kind]
        for axis, (sign, pulses) in enumerate(zip(signs, self.shapers)):
            a, t = pulses or ([1.0], [0.0])
            middle = sum(ai * ti for ai, ti in zip(a, t)) / sum(a)
            result += sign * sum(
                ai / sum(a) * self._axis(axis, time - ti + middle)
                for ai, ti in zip(a, t)
            )
        return result

    def call(self, start, end, size=4096):
        """One call: its pieces, and where the next one starts."""
        count = ffi_lib.phase_export_motion(
            self.sk, start, end, PARAMS, OUT, size, NEXT_TIME
        )
        assert count <= size
        pieces = [
            Piece(p.print_time, p.duration, p.p0, p.c1, p.c2)
            for p in OUT[0:count]
        ]
        return pieces, NEXT_TIME[0]

    def export(self, window=None, size=4096):
        """All pieces, as the host asks for them."""
        time, last = self.start - 1.0, self.end + 1.0
        pieces, end = [], time
        while end < last:
            end = min(end + window, last) if window else last
            while True:
                part, next_time = self.call(time, end, size)
                assert next_time >= time
                pieces += part
                time = next_time
                if len(part) < size:
                    break
        return pieces


def is_rest(piece):
    return piece.c1 == piece.c2 == 0.0


def runs(pieces):
    """Pieces that follow each other without a gap."""
    groups = []
    for p in pieces:
        last = groups[-1][-1] if groups else None
        if last and abs(p.time - last.time - last.duration) <= SLACK:
            groups[-1].append(p)
        else:
            assert last is None or p.time > last.time + last.duration
            groups.append([p])
    return groups


def check(motion, pieces, count=1, error=PHASE_UNIT):
    """The pieces follow the model, in count runs that end with a rest."""
    groups = runs(pieces)
    assert len(groups) == count
    # Nothing is missing: each run starts where the last one came to rest
    position = motion.model(motion.start - 1.0)
    for group in groups:
        assert abs(group[0].p0 - position) <= error
        position = group[-1].p0
        for p in group:
            assert MIN_DURATION - SLACK <= p.duration <= MAX_DURATION + SLACK
            # The fit is checked at some points. Only pieces too short to
            # split may miss it there.
            points = max(3, math.ceil(p.duration / CHECK_INTERVAL))
            splits = p.duration >= 2 * MIN_DURATION
            fit = min(error, 1.001 * TOLERANCE) if splits else error
            for count, limit in ((points, fit), (16, error)):
                for k in range(count + 1):
                    s = k / count
                    got = p.p0 + p.c1 * s + p.c2 * s * s
                    want = motion.model(p.time + s * p.duration)
                    assert abs(got - want) <= limit
        assert is_rest(group[-1]) and not is_rest(group[-2])
        assert group[-1].duration == pytest.approx(MIN_DURATION)
    assert abs(position - motion.model(motion.end + 1.0)) <= error


@pytest.mark.parametrize(
    "shaper,name",
    [
        *((shaper, "corner") for shaper in (None, *SHAPERS)),
        *(("mzv", name) for name in ("move", "arc", "two-moves")),
        (None, "two-moves"),
    ],
)
def test_pieces_follow_the_motion(shaper, name):
    motion = Motion(name, x=shaper)
    pieces = motion.export()
    check(motion, pieces, 2 if name == "two-moves" else 1)
    # and nothing else is sent, before or after
    pre = ffi_lib.itersolve_get_gen_steps_pre_active(motion.sk)
    post = ffi_lib.itersolve_get_gen_steps_post_active(motion.sk)
    assert (pre > 0.0) == (post > 0.0) == (shaper is not None)
    assert pieces[0].time >= motion.start - pre - SLACK
    assert pieces[-1].time <= motion.end + post + SLACK


@pytest.mark.parametrize("kind", [b"+", b"-"])
def test_corexy_with_a_shaper_for_each_axis(kind):
    motion = Motion("corner", x="mzv", y="ei", kind=kind)
    check(motion, motion.export())


def test_unshaped_pieces_are_exact_and_as_long_as_the_moves():
    # the longest piece is half as long as the cruise
    for name, count in (("move", 4), ("arc", 40)):
        motion = Motion(name)
        pieces = motion.export()
        check(motion, pieces, error=1e-9)
        assert len(pieces) == count + 1


@pytest.mark.parametrize(
    "name,shaper", [("tiny-moves", None), ("tiny-end", "zv")]
)
def test_moves_shorter_than_the_shortest_piece(name, shaper):
    motion = Motion(name, x=shaper)
    check(motion, motion.export())


@pytest.mark.parametrize("shapers", [{}, dict(x="mzv"), dict(y="mzv")])
def test_a_move_of_the_other_axis(shapers):
    assert Motion("other-axis", **shapers).export() == []
    # and its shaper
    if "y" in shapers:
        assert Motion("move", y="mzv").export() == Motion("move").export()


@pytest.mark.parametrize("shaper", [None, "mzv"])
@pytest.mark.parametrize("window", [0.25, 1e-3])
def test_windows_give_the_same_motion(shaper, window):
    motion = Motion("arc", x=shaper)
    check(motion, motion.export(window))


@pytest.mark.parametrize("shaper", [None, "mzv"])
def test_a_window_shorter_than_the_shortest_piece_waits(shaper):
    motion = Motion("move", x=shaper)
    assert motion.call(1.1, 1.1 + 0.4 * MIN_DURATION) == ([], 1.1)
    end = 1.1 + 1.2 * MIN_DURATION
    ((piece,), next_time) = motion.call(1.1, end)
    assert piece.time == 1.1 and next_time == pytest.approx(end)


def test_a_rest_in_a_used_buffer_stands_still():
    motion = Motion("move")
    memory = ffi_main.buffer(OUT)
    memory[:] = b"\x41" * len(memory)
    (*_, rest), _ = motion.call(0.0, 3.0)
    assert rest.c1 == rest.c2 == 0.0


@pytest.mark.parametrize("size", [1, 8])
def test_a_full_buffer_is_continued(size):
    motion = Motion("arc", x="mzv")
    assert motion.export(size=size) == motion.export()


def test_windows_that_end_near_the_ends_of_the_motion():
    motion = Motion("move", x="mzv")
    end = motion.export()[-1].time
    # before the move that starts it, too late for one more piece, and with it
    for window in (1.0 - 0.002, end - 0.4 * MIN_DURATION, end):
        first, next_time = motion.call(0.0, window)
        assert first and next_time <= window + MIN_DURATION
        check(motion, first + motion.call(next_time, 3.0)[0])


@pytest.mark.parametrize("start", [1e5, 4e6])
def test_large_print_times(start):
    motion = Motion("arc", x="mzv", start=start)
    pieces = motion.export()
    check(motion, pieces)
    assert len(pieces) == len(Motion("arc", x="mzv").export())
    # The host joins pieces by their times, to half a tick at 520 MHz
    for p, following in zip(pieces, pieces[1:]):
        assert abs(p.time + p.duration - following.time) < 0.5 / 520e6


@pytest.mark.parametrize("shaper", [None, "mzv"])
def test_a_stepper_without_a_motion_queue(shaper):
    # Z tilt and gantry leveling take it away while they flush
    motion = Motion("move", x=shaper)
    ffi_lib.itersolve_set_trapq(motion.sk, ffi_main.NULL, 0.0125)
    assert motion.call(0.0, 3.0) == ([], 3.0)


def test_nothing_without_moves():
    assert Motion(None).export() == Motion(None, x="mzv").export() == []
