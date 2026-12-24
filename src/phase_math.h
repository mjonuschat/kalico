#ifndef __PHASE_MATH_H
#define __PHASE_MATH_H

#include <stdint.h> // uint32_t

#define PHASE_UNITS 1024
#define PHASE_FRAC_BITS 8
// Peak coil current in driver units
#define PHASE_AMPLITUDE 248

// Speeds are in Q8 phase units per 2^PHASE_SPEED_SHIFT clock ticks
#define PHASE_SPEED_SHIFT 20

// A sine shift that is whole up to one speed and gone from another on
struct phase_fade {
    // slope is 2^31 / (zero - full)
    uint32_t full, zero, slope;
    // Q8 phase units, phase units
    uint16_t mag, phase;
    uint8_t harmonic;
};

struct phase_correction {
    // The shift at each phase, in Q8 phase units, and one that fades
    int16_t table[PHASE_UNITS];
    struct phase_fade fade;
};

void phase_currents(uint32_t pos_q8, const int16_t *corr
                    , uint8_t swap_coils, int32_t shift
                    , int16_t *coil_a, int16_t *coil_b);
int32_t phase_fade_shift(const struct phase_fade *f, uint32_t pos_q8
                         , uint64_t speed);

#endif // phase_math.h
