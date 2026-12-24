// Export trapq moves as quadratic position segments for phase stepping
//
// Copyright (C) 2026  Kalico contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <math.h> // ceil, fabs
#include <stddef.h> // offsetof
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "list.h" // list_for_each_entry
#include "phase_export.h" // phase_export_motion
#include "trapq.h" // struct trapq

// Tolerance when comparing a piece start time against the window edges
#define WINDOW_EPSILON 1e-9

/****************************************************************
 * Position at any print time
 ****************************************************************/

// Find the move of sk's trapq that contains print_time, searching from
// hint. Before the first move this is the first move, and after the last
// it is the tail sentinel.
static struct move *
find_move(struct trapq *tq, struct move *hint, double print_time)
{
    struct move *head = list_first_entry(&tq->moves, struct move, node);
    struct move *tail = list_last_entry(&tq->moves, struct move, node);
    struct move *first = list_next_entry(head, node);
    struct move *m = hint;
    if (!m || m == head)
        m = first;
    while (m != first && print_time < m->print_time)
        m = list_prev_entry(m, node);
    while (m != tail && print_time >= m->print_time + m->move_t)
        m = list_next_entry(m, node);
    return m;
}

static double
position_at(struct stepper_kinematics *sk, struct move **hint
            , double print_time)
{
    struct trapq *tq = sk->tq;
    struct move *head = list_first_entry(&tq->moves, struct move, node);
    struct move *first = list_next_entry(head, node);
    struct move *m = find_move(tq, *hint, print_time);
    *hint = m;
    if (m == first && print_time < m->print_time) {
        // No motion before this time, and a shaper must not look back past
        // the head of the list: use the start position of the first move
        return itersolve_calc_position_from_coord(
            sk, m->start_pos.x, m->start_pos.y, m->start_pos.z);
    }
    return sk->calc_position_cb(sk, m, print_time - m->print_time);
}

/****************************************************************
 * Ranges of motion
 ****************************************************************/

struct motion_range {
    double start, end; // end is the time R after which the stepper is at rest
};

// Same test as check_active() in itersolve.c
static int
move_is_active(struct stepper_kinematics *sk, struct move *m)
{
    int af = sk->active_flags;
    return ((af & AF_X && m->axes_r.x != 0.)
            || (af & AF_Y && m->axes_r.y != 0.)
            || (af & AF_Z && m->axes_r.z != 0.));
}

// Find the next range of motion, starting the search at *cursor, which is
// left at the first move that is not part of the range
static int
next_range(struct stepper_kinematics *sk, struct move **cursor
           , double min_duration, struct motion_range *r)
{
    struct trapq *tq = sk->tq;
    struct move *head = list_first_entry(&tq->moves, struct move, node);
    struct move *tail = list_last_entry(&tq->moves, struct move, node);
    struct move *m = *cursor;
    int have = 0;
    if (m == head)
        m = list_next_entry(head, node);
    for (; m != tail; m = list_next_entry(m, node)) {
        if (m->move_t <= 0. || !move_is_active(sk, m))
            continue;
        double start = m->print_time - sk->gen_steps_pre_active;
        double end = m->print_time + m->move_t + sk->gen_steps_post_active;
        if (!have) {
            r->start = start;
            r->end = end;
            have = 1;
        } else if (start < r->end + min_duration - WINDOW_EPSILON) {
            if (end > r->end)
                r->end = end;
        } else {
            break;
        }
    }
    *cursor = m;
    return have;
}


/****************************************************************
 * Cutting a range into pieces
 ****************************************************************/

// Fit a quadratic through the stepper position at the start, middle and
// end of [start, end) and check it against the position function
static int
fit_and_check(struct stepper_kinematics *sk, struct move **hint
              , const struct phase_export_params *params
              , double start, double end, struct phase_export_seg *seg)
{
    double len = end - start;
    double f0 = position_at(sk, hint, start);
    double fm = position_at(sk, hint, start + .5 * len);
    double f1 = position_at(sk, hint, end);
    double c2 = 2. * (f0 + f1) - 4. * fm;
    seg->print_time = start;
    seg->duration = len;
    seg->p0 = f0;
    seg->c2 = c2;
    seg->c1 = f1 - f0 - c2;
    int intervals = (int)ceil(len / params->check_interval);
    if (intervals < 3)
        intervals = 3;
    int i;
    for (i = 1; i < intervals; i++) {
        double frac = (double)i / intervals;
        double fit = seg->p0 + seg->c1 * frac + seg->c2 * frac * frac;
        double truth = position_at(sk, hint, start + frac * len);
        if (fabs(fit - truth) > params->tolerance)
            return 0;
    }
    return 1;
}

// The end of the first candidate piece from start in a range ending at
// range_end, before the window and the fit are considered
static double
candidate_end(struct stepper_kinematics *sk, struct move **hint
              , const struct phase_export_params *params
              , double start, double range_end)
{
    double cap = start + params->max_duration;
    double end = cap < range_end ? cap : range_end;
    if (!sk->gen_steps_pre_active && !sk->gen_steps_post_active) {
        // Unshaped motion is one quadratic up to the next move boundary
        struct trapq *tq = sk->tq;
        struct move *tail = list_last_entry(&tq->moves, struct move, node);
        struct move *m = find_move(tq, *hint, start);
        for (; m != tail; m = list_next_entry(m, node)) {
            double boundary = m->print_time + m->move_t;
            if (boundary >= end)
                break;
            if (boundary - start >= params->min_duration) {
                end = boundary;
                break;
            }
        }
    }
    if (end < range_end
        && range_end - end < params->min_duration - WINDOW_EPSILON) {
        // Do not leave a remainder shorter than the shortest piece
        if (range_end - start <= params->max_duration)
            end = range_end;
        else
            end = range_end - params->min_duration;
    }
    return end;
}

int __visible
phase_export_motion(struct stepper_kinematics *sk, double start_time
                    , double end_time, const struct phase_export_params *params
                    , struct phase_export_seg *out, int max
                    , double *next_time)
{
    struct trapq *tq = sk->tq;
    int count = 0;
    double last_end = start_time;
    if (!tq) {
        // Leveling detaches a stepper while it flushes
        *next_time = end_time;
        return 0;
    }
    trapq_check_sentinels(tq);
    struct move *cursor = list_first_entry(&tq->moves, struct move, node);
    struct move *hint = NULL;
    struct motion_range r;
    double min_d = params->min_duration;
    while (next_range(sk, &cursor, min_d, &r)) {
        if (r.end < start_time - WINDOW_EPSILON)
            continue; // motion and rest piece exported by an earlier call
        if (r.start >= end_time)
            break;
        double t = r.start > start_time ? r.start : start_time;
        while (r.end - t > WINDOW_EPSILON) {
            if (count >= max)
                goto stopped;
            double e = candidate_end(sk, &hint, params, t, r.end);
            if (e > end_time + WINDOW_EPSILON) {
                // The window cuts the candidate
                e = end_time;
                if (r.end - e < min_d - WINDOW_EPSILON)
                    e = r.end - min_d;
                if (e - t < min_d - WINDOW_EPSILON)
                    goto stopped;
            }
            struct phase_export_seg *seg = &out[count];
            while (!fit_and_check(sk, &hint, params, t, e, seg)
                   && e - t >= 2. * min_d)
                e = t + .5 * (e - t);
            count++;
            last_end = t = e;
        }
        // Rest piece: it depends only on the position at r.end, so it is
        // sent when r.end is inside the window, though it may reach up to
        // min_d past end_time
        if (r.end > end_time + WINDOW_EPSILON || count >= max)
            goto stopped;
        struct phase_export_seg *rest = &out[count++];
        rest->print_time = r.end;
        rest->duration = min_d;
        rest->p0 = position_at(sk, &hint, r.end);
        rest->c1 = rest->c2 = 0.;
        last_end = r.end + min_d;
    }
    *next_time = last_end > end_time ? last_end : end_time;
    return count;
stopped:
    *next_time = last_end;
    return count;
}
