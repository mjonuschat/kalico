# Phase stepping: corrections and the wire format of segments
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
from collections import namedtuple

PHASE_UNITS = 1024
Q8 = 256
MAX_SEGMENT_TICKS = (1 << 26) - 1
# Speeds are in Q8 phase units per 2^SPEED_SHIFT mcu clock ticks
SPEED_SHIFT = 20


# A shift of size * sin(h * phase + angle), in radians. fade: None, or the two
# speeds between which it fades out.
Term = namedtuple("Term", "h size angle fade")
# Terms while the phase of the motor rises, and while it falls
Correction = namedtuple("Correction", "rising falling")
MAX_HARMONIC = 16
# Largest correction of a harmonic, in radians
MAX_CORRECTION = 0.06


def parse_terms(values):
    """Terms from (h, size, angle) or (h, size, angle, fade from, fade to)."""
    terms = []
    for value in values:
        if len(value) not in (3, 5):
            raise ValueError("a term has 3 or 5 values")
        h, size, angle, *fade = value
        if h != int(h) or not 1 <= h <= MAX_HARMONIC:
            raise ValueError("harmonic %s out of range" % (h,))
        if not 0.0 <= size <= MAX_CORRECTION or not math.isfinite(angle):
            raise ValueError("correction of harmonic %d out of range" % (h,))
        if fade and not 0.0 <= fade[0] < fade[1] < math.inf:
            raise ValueError("fade speeds of harmonic %d out of order" % (h,))
        terms.append(Term(int(h), size, angle, tuple(fade) or None))
    if len({t.h for t in terms}) != len(terms):
        raise ValueError("a harmonic is given twice")
    if sum(t.fade is not None for t in terms) > 1:
        raise ValueError("only one harmonic can fade")
    return terms


def format_terms(terms):
    return ", ".join(
        ":".join(
            ["%d" % (t.h,), "%.5f" % (t.size,), "%.4f" % (t.angle,)]
            + ["%.1f" % (v,) for v in t.fade or ()]
        )
        for t in terms
    )


def encode_segment(clock, duration, p0, c1, c2):
    """Phase units in, wire fields out:
    (clock & 0xFFFFFFFF, duration, inv, shift, p0_q8 & 0xFFFFFFFF, c1_q8, c2_q8)
    """
    if not 1 <= duration <= MAX_SEGMENT_TICKS:
        raise ValueError("segment duration out of range")
    shift = (duration - 1).bit_length()
    inv = (1 << (31 + shift)) // duration
    c1_q8 = int(round(c1 * Q8))
    c2_q8 = int(round(c2 * Q8))
    for c in (c1_q8, c2_q8):
        if not -(1 << 31) <= c < (1 << 31):
            raise ValueError("segment coefficient out of range")
    return (
        clock & 0xFFFFFFFF,
        duration,
        inv,
        shift,
        int(round(p0 * Q8)) & 0xFFFFFFFF,
        c1_q8,
        c2_q8,
    )


def encode_fade(harmonic, mag, pha, full_speed, zero_speed, mcu_freq):
    """A sine shift mag * sin(harmonic * phase + pha), in radians, that fades
    out between two speeds in phase units per second. Wire fields out:
    (harmonic, mag_q8, phase, full, zero, slope)
    """
    if not 0 <= full_speed < zero_speed:
        raise ValueError("fade speeds out of order")
    full, zero = (
        int(round(v * Q8 * (1 << SPEED_SHIFT) / mcu_freq))
        for v in (full_speed, zero_speed)
    )
    mag_q8 = int(round(mag * PHASE_UNITS / (2.0 * math.pi) * Q8))
    if not 0 <= mag_q8 < 32768 or not 0 <= harmonic < 256:
        raise ValueError("fade out of range")
    if zero <= full or zero >= 1 << 32:
        raise ValueError("fade speeds out of range")
    phase = int(round(pha * PHASE_UNITS / (2.0 * math.pi))) % PHASE_UNITS
    return (harmonic, mag_q8, phase, full, zero, (1 << 31) // (zero - full))


def build_correction_table(harmonics):
    """(harmonic, magnitude in radians, phase in radians) -> 1024 int16
    shifts in Q8 phase units."""
    table = []
    for i in range(PHASE_UNITS):
        rad = sum(
            m * math.sin(h * 2.0 * math.pi * i / PHASE_UNITS + p)
            for h, m, p in harmonics
        )
        v = int(round(rad * PHASE_UNITS / (2.0 * math.pi) * Q8))
        table.append(max(-32768, min(32767, v)))
    return table
