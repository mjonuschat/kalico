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
struct phase_fade {
    uint32_t full, zero, slope;
    uint16_t mag, phase;
    uint8_t harmonic;
};
struct phase_correction {
    int16_t table[1024];
    struct phase_fade fade;
};
void phase_currents(uint32_t pos_q8, const int16_t *corr
                    , uint8_t swap_coils, int32_t shift
                    , int16_t *coil_a, int16_t *coil_b);
int32_t phase_fade_shift(const struct phase_fade *f, uint32_t pos_q8
                         , uint64_t speed);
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
    """The firmware's functions, with fades as wire fields."""

    def __init__(self, ffi, lib):
        self.ffi, self.lib = ffi, lib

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


def make_fade(harmonic=4, mag=0.03, pha=0.5, full=25.0, zero=50.0):
    """Speeds in mm/s of a motor with 0.8 mm per electrical cycle."""
    return pm.encode_fade(
        harmonic, mag, pha, full * UNITS_PER_MM, zero * UNITS_PER_MM, MCU_FREQ
    )


# The Python reference


def test_correction_table():
    table = pm.build_correction_table([(2, 0.1, 0.0)])
    # the second harmonic peaks at 1/8 of the cycle
    assert table[0] == 0
    assert table[128] == round(0.1 * 1024 / (2 * math.pi) * 256) == max(table)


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


# The firmware against the reference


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
