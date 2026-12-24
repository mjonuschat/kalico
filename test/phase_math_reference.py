# Reference for src/phase_math.c, on the wire fields of phase_math.py
#
# Copyright (C) 2026  Kalico contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

from klippy.extras.phase_math import PHASE_UNITS, SPEED_SHIFT

AMPLITUDE = 248

SIN_TABLE = [
    int(round(32767.0 * math.sin(2.0 * math.pi * i / PHASE_UNITS)))
    for i in range(PHASE_UNITS)
]


def _scale(fields, t):
    _clock, duration, inv, shift, _p0, _c1, _c2 = fields
    if t >= duration:
        return 1 << 31
    return (t * inv) >> shift


def eval_segment(fields, t):
    _clock, _duration, _inv, _shift, p0, c1, c2 = fields
    s = _scale(fields, t)
    pos = p0 + ((c1 * s) >> 31) + ((((c2 * s) >> 31) * s) >> 31)
    return pos & 0xFFFFFFFF


def segment_speed(fields, t):
    """Q8 phase units per 2^SPEED_SHIFT mcu clock ticks."""
    _clock, _duration, inv, shift, _p0, c1, c2 = fields
    vel = c1 + ((c2 * 2 * _scale(fields, t)) >> 31)
    return (min(abs(vel), 0x7FFFFFFF) * inv) >> (31 - SPEED_SHIFT + shift)


def fade_shift(fade, pos_q8, speed):
    """The shift of a fade at a position, in Q8 phase units."""
    harmonic, mag, phase, full, zero, slope = fade
    if speed >= zero:
        return 0
    if speed > full:
        mag = (mag * (((zero - speed) * slope) >> 16)) >> 15
    idx = (harmonic * ((pos_q8 >> 8) & 1023) + phase) & 1023
    return (mag * SIN_TABLE[idx]) >> 15


def currents(pos_q8, corr, swap_coils=True, shift=0):
    shifted = pos_q8 + shift
    if corr is not None:
        shifted += corr[(pos_q8 >> 8) & 1023]
    ph = ((shifted + 128) >> 8) & 1023
    sin_v = SIN_TABLE[ph]
    cos_v = SIN_TABLE[(ph + 256) & 1023]
    coil_a = (AMPLITUDE * cos_v + 16384) >> 15
    coil_b = (AMPLITUDE * sin_v + 16384) >> 15
    if swap_coils:
        return coil_a, coil_b
    return coil_b, coil_a
