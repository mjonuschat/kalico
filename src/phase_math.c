// Phase stepping arithmetic
//
// Copyright (C) 2026  Kalico contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "phase_math.h" // phase_currents

// round(32767 * sin(2*pi*i/1024)) for a quarter of the cycle
static const int16_t sin_table[PHASE_UNITS / 4 + 1] = {
    0, 201, 402, 603, 804, 1005, 1206, 1407, 1608, 1809,
    2009, 2210, 2410, 2611, 2811, 3012, 3212, 3412, 3612, 3811,
    4011, 4210, 4410, 4609, 4808, 5007, 5205, 5404, 5602, 5800,
    5998, 6195, 6393, 6590, 6786, 6983, 7179, 7375, 7571, 7767,
    7962, 8157, 8351, 8545, 8739, 8933, 9126, 9319, 9512, 9704,
    9896, 10087, 10278, 10469, 10659, 10849, 11039, 11228, 11417, 11605,
    11793, 11980, 12167, 12353, 12539, 12725, 12910, 13094, 13279, 13462,
    13645, 13828, 14010, 14191, 14372, 14553, 14732, 14912, 15090, 15269,
    15446, 15623, 15800, 15976, 16151, 16325, 16499, 16673, 16846, 17018,
    17189, 17360, 17530, 17700, 17869, 18037, 18204, 18371, 18537, 18703,
    18868, 19032, 19195, 19357, 19519, 19680, 19841, 20000, 20159, 20317,
    20475, 20631, 20787, 20942, 21096, 21250, 21403, 21554, 21705, 21856,
    22005, 22154, 22301, 22448, 22594, 22739, 22884, 23027, 23170, 23311,
    23452, 23592, 23731, 23870, 24007, 24143, 24279, 24413, 24547, 24680,
    24811, 24942, 25072, 25201, 25329, 25456, 25582, 25708, 25832, 25955,
    26077, 26198, 26319, 26438, 26556, 26674, 26790, 26905, 27019, 27133,
    27245, 27356, 27466, 27575, 27683, 27790, 27896, 28001, 28105, 28208,
    28310, 28411, 28510, 28609, 28706, 28803, 28898, 28992, 29085, 29177,
    29268, 29358, 29447, 29534, 29621, 29706, 29791, 29874, 29956, 30037,
    30117, 30195, 30273, 30349, 30424, 30498, 30571, 30643, 30714, 30783,
    30852, 30919, 30985, 31050, 31113, 31176, 31237, 31297, 31356, 31414,
    31470, 31526, 31580, 31633, 31685, 31736, 31785, 31833, 31880, 31926,
    31971, 32014, 32057, 32098, 32137, 32176, 32213, 32250, 32285, 32318,
    32351, 32382, 32412, 32441, 32469, 32495, 32521, 32545, 32567, 32589,
    32609, 32628, 32646, 32663, 32678, 32692, 32705, 32717, 32728, 32737,
    32745, 32752, 32757, 32761, 32765, 32766, 32767,
};

static int32_t
sine(uint32_t phase)
{
    uint32_t half = PHASE_UNITS / 2, i = phase & (half - 1);
    int32_t v = sin_table[i <= half / 2 ? i : half - i];
    return phase & half ? -v : v;
}

// The shift of a fade at a position, in Q8 phase units
int32_t
phase_fade_shift(const struct phase_fade *f, uint32_t pos_q8, uint64_t speed)
{
    if (speed >= f->zero)
        return 0;
    uint32_t mag = f->mag;
    if (speed > f->full)
        mag = (mag * (((f->zero - (uint32_t)speed) * f->slope) >> 16)) >> 15;
    uint32_t ph = (pos_q8 >> PHASE_FRAC_BITS) & (PHASE_UNITS - 1);
    uint32_t idx = (f->harmonic * ph + f->phase) & (PHASE_UNITS - 1);
    return ((int32_t)mag * sine(idx)) >> 15;
}

void
phase_currents(uint32_t pos_q8, const int16_t *corr
               , uint8_t swap_coils, int32_t shift
               , int16_t *coil_a, int16_t *coil_b)
{
    uint32_t shifted = pos_q8 + (uint32_t)shift;
    shifted += (uint32_t)(int32_t)corr[(pos_q8 >> PHASE_FRAC_BITS)
                                       & (PHASE_UNITS - 1)];
    uint32_t ph = ((shifted + 128) >> PHASE_FRAC_BITS) & (PHASE_UNITS - 1);
    int32_t sin_v = sine(ph);
    int32_t cos_v = sine(ph + PHASE_UNITS / 4);
    int32_t a = (PHASE_AMPLITUDE * cos_v + 16384) >> 15;
    int32_t b = (PHASE_AMPLITUDE * sin_v + 16384) >> 15;
    if (swap_coils) {
        *coil_a = a;
        *coil_b = b;
    } else {
        *coil_a = b;
        *coil_b = a;
    }
}
