# Test phase stepping arithmetic against its C implementation
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import pathlib
import subprocess

import phase_math_reference as ref
import pytest

from klippy.extras import phase_math as pm

SRC_DIR = pathlib.Path(__file__).parent.parent / "src"

CDEF = """
enum { PT_SEND = 1, PT_DONE = 2 };
struct phase_segment {
    uint32_t clock, duration;
    uint32_t inv;
    uint8_t shift;
    uint32_t p0;
    int32_t c1, c2;
};
struct phase_track {
    struct phase_segment seg;
    uint8_t have_seg;
    int8_t dir;
    uint32_t hold_pos;
    uint8_t swap_coils;
    int16_t cur_a, cur_b;
    int16_t last_a, last_b;
};
struct phase_fade {
    uint32_t full, zero, slope;
    uint16_t mag, phase;
    uint8_t harmonic;
};
struct phase_correction {
    int16_t table[1024];
    struct phase_fade fade;
};
int phase_segment_ends_at_rest(const struct phase_segment *s);
void phase_currents(uint32_t pos_q8, const int16_t *corr
                    , uint8_t swap_coils, int32_t shift
                    , int16_t *coil_a, int16_t *coil_b);
int32_t phase_fade_shift(const struct phase_fade *f, uint32_t pos_q8
                         , uint64_t speed);
void phase_encode_frame(int16_t coil_a, int16_t coil_b, uint8_t frame[5]);
void phase_track_init(struct phase_track *tr, uint32_t pos_q8
                      , uint8_t swap_coils);
void phase_track_load(struct phase_track *tr, const struct phase_segment *s);
int phase_track_tick(struct phase_track *tr, uint32_t now
                     , const struct phase_correction *corrections
                     , uint8_t frame[5]);
void phase_track_sent(struct phase_track *tr);
"""

MCU_FREQ = 520e6
UNITS_PER_MM = 1024 / 0.8
NO_FADE = (0, 0, 0, 0, 0, 0)


@pytest.fixture(scope="session")
def lib(tmp_path_factory):
    import cffi

    ffi = cffi.FFI()
    ffi.cdef(CDEF)
    built = tmp_path_factory.mktemp("phase_math") / "phase_math.so"
    subprocess.check_call(
        ["gcc", "-O2", "-shared", "-fPIC", "-I", str(SRC_DIR)]
        + ["-o", str(built), str(SRC_DIR / "phase_math.c")]
    )
    return Lib(ffi, ffi.dlopen(str(built)))


class Lib:
    """The firmware's functions, with segments and fades as wire fields."""

    def __init__(self, ffi, lib):
        self.ffi, self.lib = ffi, lib

    def segment(self, fields):
        return self.ffi.new("struct phase_segment *", list(fields))

    def fade(self, fields):
        names = ("harmonic", "mag", "phase", "full", "zero", "slope")
        return dict(zip(names, fields))

    def corrections(self, tables, fades):
        return self.ffi.new(
            "struct phase_correction[2]",
            [
                dict(table=table or [0] * 1024, fade=self.fade(fade))
                for table, fade in zip(tables, fades)
            ],
        )

    def currents(self, pos_q8, table, swap_coils=True, shift=0):
        a, b = self.ffi.new("int16_t *"), self.ffi.new("int16_t *")
        self.lib.phase_currents(
            pos_q8,
            self.ffi.new("int16_t[]", table or [0] * 1024),
            swap_coils,
            shift,
            a,
            b,
        )
        return a[0], b[0]


class Track:
    def __init__(self, lib, position=0.0, swap_coils=True):
        self.lib, self.track = lib, lib.ffi.new("struct phase_track *")
        self.start(position, swap_coils)

    def start(self, position, swap_coils=True):
        self.lib.lib.phase_track_init(
            self.track, int(position * 256), swap_coils
        )

    def load(self, fields):
        self.lib.lib.phase_track_load(self.track, self.lib.segment(fields))

    def tick(self, now, rising=None, falling=None, fades=(NO_FADE, NO_FADE)):
        """What is to be done, and the currents."""
        lib, frame = self.lib, self.lib.ffi.new("uint8_t[5]")
        flags = lib.lib.phase_track_tick(
            self.track,
            now,
            lib.corrections((rising, falling), fades),
            frame,
        )
        self.frame = bytes(frame)
        return flags, (self.track.cur_a, self.track.cur_b)


def make_fade(harmonic=4, mag=0.03, pha=0.5, full=25.0, zero=50.0):
    """Speeds in mm/s of a motor with 0.8 mm per electrical cycle."""
    return pm.encode_fade(
        harmonic, mag, pha, full * UNITS_PER_MM, zero * UNITS_PER_MM, MCU_FREQ
    )


def cruise(speed, p0=100.0, duration=0.05):
    ticks = int(duration * MCU_FREQ)
    return pm.encode_segment(0, ticks, p0, speed * UNITS_PER_MM * duration, 0.0)


# The Python reference


def test_correction_table():
    table = pm.build_correction_table([(2, 0.1, 0.0)])
    # the second harmonic peaks at 1/8 of the cycle
    assert table[0] == 0
    assert table[128] == round(0.1 * 1024 / (2 * math.pi) * 256) == max(table)


@pytest.mark.parametrize("c1,c2", [(12800.0, 10000.0), (-12800.0, -3000.5)])
@pytest.mark.parametrize("ticks", [1, 2, 3, 52000000, pm.MAX_SEGMENT_TICKS])
def test_segments(lib, ticks, c1, c2):
    fields = pm.encode_segment(1000, ticks, 12345.5, c1, c2)
    track = Track(lib)
    track.load(fields)
    samples = {0, 1, ticks // 5, ticks // 3, ticks // 2, ticks - 1, ticks}
    for t in sorted(samples):
        s = t / ticks
        got = ref.eval_segment(fields, t)
        # within a phase unit
        assert abs(got / 256 - (12345.5 + (c1 + c2 * s) * s) % (1 << 24)) < 1
        assert track.tick(1000 + t)[1] == ref.currents(got, None)
    # the exact position is kept
    assert track.track.hold_pos == got


def test_what_counts_as_at_rest(lib):
    # speed at the end: c1 + 2 * c2, in 1/256 of a phase unit
    for c2, at_rest in (
        (-0.5, True),
        (-0.375, True),
        (-0.37, False),
        (-0.63, False),
    ):
        fields = pm.encode_segment(0, 1000, 0.0, 1.0, c2)
        segment = lib.segment(fields)
        assert bool(lib.lib.phase_segment_ends_at_rest(segment)) == at_rest


def test_segment_limits():
    # signed 32 bits with 8 for the fraction
    limit = (1 << 31) / 256.0
    pm.encode_segment(0, 100, 0.0, limit - 1.0, -limit)
    for c1, c2 in ((limit, 0.0), (0.0, -limit - 1.0)):
        with pytest.raises(ValueError, match="out of range"):
            pm.encode_segment(0, 100, 0.0, c1, c2)


@pytest.mark.parametrize(
    "terms",
    [
        (0, 0.01, 0),
        (17, 0.01, 0),
        (1.5, 0.01, 0),
        (1, 0.07, 0),
        (1, -0.01, 0),
        (1, 0.01),
        (1, 0.01, 0, 30),
        (1, 0.01, 0, 60, 30),
        (1, math.nan, 0),
        [(1, 0.01, 0), (1, 0.01, 1)],
        [(1, 0.01, 0, 30, 60), (2, 0.01, 0, 30, 60)],
    ],
    ids=str,
)
def test_bad_corrections(terms):
    with pytest.raises(ValueError):
        pm.parse_terms(terms if isinstance(terms, list) else [terms])


@pytest.mark.parametrize(
    "bad",
    [
        dict(full=50.0, zero=50.0),
        dict(full=-1.0),
        dict(mag=1.0),
        dict(mag=-0.01),
        dict(harmonic=256),
        dict(full=25.0, zero=25.00001),
    ],
    ids=str,
)
def test_bad_fades(bad):
    with pytest.raises(ValueError):
        make_fade(**bad)


@pytest.mark.parametrize(
    "speed,part",
    [(0.5, 1), (20, 1), (25, 1), (-37.5, 0.5), (49, 0.04), (50, 0), (565, 0)],
)
def test_a_fade_follows_the_speed(speed, part):
    fade, peak = make_fade(), 0.03 * 1024 / (2 * math.pi) * 256
    for duration in (0.001, 0.05):
        fields = cruise(speed, duration=duration)
        v = ref.segment_speed(fields, fields[1] // 3)
        for pos in range(0, 1024, 7):
            wave = math.sin(4 * 2 * math.pi * pos / 1024 + 0.5)
            got = ref.fade_shift(fade, pos << 8, v)
            assert abs(got - part * peak * wave) < 0.01 * peak


# The firmware against the reference


def test_currents_and_frames(lib):
    # a frame writes register 0x2D: coil B, then coil A, 9 bits each
    for phase, a, b, words in (
        (0, 248, 0, (0x00, 0x00, 0x00, 0xF8)),
        (256, 0, 248, (0x00, 0xF8, 0x00, 0x00)),
        (512, -248, 0, (0x00, 0x00, 0x01, 0x08)),
        (768, 0, -248, (0x01, 0x08, 0x00, 0x00)),
        (400, -192, 157, (0x00, 0x9D, 0x01, 0x40)),
    ):
        track = Track(lib, phase)
        assert track.tick(0) == (lib.lib.PT_SEND, (a, b))
        assert track.frame == bytes((0xAD, *words))
        assert lib.currents(phase << 8, None, swap_coils=False) == (b, a)


def test_currents_are_shifted_and_rounded(lib):
    # a constant shift by 64 units, either way
    assert lib.currents(192 << 8, [64 << 8] * 1024) == (0, 248)
    assert lib.currents(320 << 8, [-64 << 8] * 1024) == (0, 248)
    # rounded to the nearest phase unit
    below, above = (lib.currents((100 << 8) + q, None) for q in (127, 128))
    assert below == lib.currents(100 << 8, None)
    assert above == lib.currents(101 << 8, None) != below


def test_currents_of_the_whole_cycle(lib):
    table = pm.build_correction_table([(2, 0.1, 0.0), (4, 0.05, 1.0)])
    assert min(table) < 0 < max(table)
    for correction in (None, table):
        for swap_coils in (True, False):
            for pos in range(0, 1024 << 8, 53):
                args = pos, correction, swap_coils
                assert lib.currents(*args) == ref.currents(*args)


def test_firmware_fades(lib):
    fade = make_fade(pha=-2.0)
    c = lib.ffi.new("struct phase_fade *", lib.fade(fade))
    for speed in (0, fade[3], fade[3] + 1, fade[4] - 1, fade[4], 1 << 40):
        for pos in (0, 77 << 8, 1023 << 8, 0xFFFFFFFF, 0x12345678):
            got = lib.lib.phase_fade_shift(c, pos, speed)
            assert got == ref.fade_shift(fade, pos, speed)


def test_track_holds_and_sends_only_changes(lib):
    send, done = lib.lib.PT_SEND, lib.lib.PT_DONE
    for swap_coils in (True, False):
        track = Track(lib, 100.0, swap_coils)
        track.load(pm.encode_segment(5000, 1000, 100.0, 50.0, 0.0))
        held = ref.currents(100 << 8, None, swap_coils)
        assert track.tick(4000) == (send, held)
        # not sent, so again
        assert track.tick(4001) == (send, held)
        lib.lib.phase_track_sent(track.track)
        assert track.tick(4500) == (0, held)
        end = ref.currents(150 << 8, None, swap_coils)
        assert track.tick(6000) == (send | done, end)
        assert track.tick(7000)[1] == end
        # entered again at the same place: sent although nothing changed
        lib.lib.phase_track_sent(track.track)
        track.load(pm.encode_segment(8000, 1000, 150.0, 50.0, 0.0))
        track.start(150.0, swap_coils)
        assert track.tick(8500) == (send, end)


def test_track_crosses_the_end_of_the_clock_and_short_segments(lib):
    track = Track(lib)
    track.load(pm.encode_segment(0xFFFFFF00, 0x200, 0.0, 512.0, 0.0))
    assert track.tick(0)[1] == ref.currents(256 << 8, None)
    # three segments in one tick
    track = Track(lib)
    segments = [
        pm.encode_segment(0, 10, 0.0, 10.0, 0.0),
        pm.encode_segment(10, 10, 10.0, 10.0, 0.0),
        pm.encode_segment(20, 1000, 20.0, 1000.0, 0.0),
    ]
    for fields in segments:
        track.load(fields)
        flags, currents = track.tick(520)
        assert bool(flags & lib.lib.PT_DONE) == (fields is not segments[-1])
    assert currents == ref.currents(520 << 8, None)


@pytest.mark.parametrize("direction", [1, -1])
def test_track_corrects_by_direction_and_speed(lib, direction):
    """From rest to 80 mm/s, and back at rest."""
    tables = [
        pm.build_correction_table([(1, 0.05, 0.3), (2, 0.05, 1.0)]),
        pm.build_correction_table([(1, 0.05, 2.0)]),
    ]
    fades = [make_fade(mag=0.3), make_fade(mag=0.3, pha=3.0)]
    table, fade = tables[direction < 0], fades[direction < 0]
    ticks = int(0.02 * MCU_FREQ)
    fields = pm.encode_segment(
        0, ticks, 10.0, 0.0, direction * 0.5 * 80 * UNITS_PER_MM * 0.02
    )
    track = Track(lib, 10.0)
    # before the first move it stands as after a rising phase
    start = ref.currents(
        10 << 8, tables[0], shift=ref.fade_shift(fades[0], 10 << 8, 0)
    )
    assert track.tick(0, *tables, fades)[1] == start
    track.load(fields)
    faded = []
    for i in range(1, 201):
        t = ticks * i // 200
        pos = ref.eval_segment(fields, t)
        shift = ref.fade_shift(fade, pos, ref.segment_speed(fields, t))
        faded.append(shift != 0)
        want = ref.currents(pos, table, shift=shift)
        assert track.tick(t, *tables, fades)[1] == want
    # 50 mm/s is reached at 5/8 of the acceleration
    assert any(faded[:10]) and any(faded[110:124]) and not any(faded[126:])
    # at rest: the whole shift of the last direction
    rest = ref.currents(pos, table, shift=ref.fade_shift(fade, pos, 0))
    assert track.tick(ticks + 1000, *tables, fades)[1] == rest
    track.load(pm.encode_segment(ticks + 2000, 1000, pos / 256, 0.0, 0.0))
    assert track.tick(ticks + 2500, *tables, fades)[1] == rest
    # and back the other way
    back = pm.encode_segment(
        ticks + 4000, ticks, pos / 256, -direction * 100.0, 0.0
    )
    track.load(back)
    at = ref.eval_segment(back, ticks // 2)
    shift = ref.fade_shift(
        fades[direction > 0], at, ref.segment_speed(back, ticks // 2)
    )
    want = ref.currents(at, tables[direction > 0], shift=shift)
    assert track.tick(ticks + 4000 + ticks // 2, *tables, fades)[1] == want
    # entered again
    track.start(10.0)
    assert track.tick(0, *tables, fades)[1] == start
