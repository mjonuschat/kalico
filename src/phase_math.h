#ifndef __PHASE_MATH_H
#define __PHASE_MATH_H

#include <stdint.h> // uint32_t

#define PHASE_UNITS 1024
#define PHASE_FRAC_BITS 8
// A datagram of the driver
#define PHASE_FRAME_BYTES 5
// Peak coil current in driver units
#define PHASE_AMPLITUDE 248
// |c1 + 2*c2| at or below this counts as stopped
#define PHASE_STOP_VELOCITY 64

struct phase_segment {
    // start clock and length, in MCU clock ticks
    uint32_t clock, duration;
    // s = (t * inv) >> shift is t/duration in Q0.31
    uint32_t inv;
    uint8_t shift;
    // Q24.8 phase units, wraps
    uint32_t p0;
    // Q24.8: p(s) = p0 + c1*s + c2*s*s
    int32_t c1, c2;
};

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

struct phase_track {
    struct phase_segment seg;
    uint8_t have_seg;
    // +1 or -1; starts at +1
    int8_t dir;
    // Q24.8 position while no segment is active
    uint32_t hold_pos;
    // 1: coil A gets the cosine term and B the sine term; 0: the reverse
    uint8_t swap_coils;
    // currents computed by the last tick
    int16_t cur_a, cur_b;
    // currents last confirmed sent
    int16_t last_a, last_b;
};

enum { PT_SEND = 1, PT_DONE = 2 };

int phase_segment_ends_at_rest(const struct phase_segment *s);
void phase_currents(uint32_t pos_q8, const int16_t *corr
                    , uint8_t swap_coils, int32_t shift
                    , int16_t *coil_a, int16_t *coil_b);
int32_t phase_fade_shift(const struct phase_fade *f, uint32_t pos_q8
                         , uint64_t speed);
void phase_encode_frame(int16_t coil_a, int16_t coil_b
                        , uint8_t frame[PHASE_FRAME_BYTES]);
void phase_track_init(struct phase_track *tr, uint32_t pos_q8
                      , uint8_t swap_coils);
void phase_track_load(struct phase_track *tr, const struct phase_segment *s);
// corrections: for a rising and a falling phase
int phase_track_tick(struct phase_track *tr, uint32_t now
                     , const struct phase_correction corrections[2]
                     , uint8_t frame[PHASE_FRAME_BYTES]);
void phase_track_sent(struct phase_track *tr);

#endif // phase_math.h
