#ifndef PHASE_EXPORT_H
#define PHASE_EXPORT_H

struct stepper_kinematics;

// One piece of a stepper's motion: p(s) = p0 + c1*s + c2*s*s, s in 0..1
struct phase_export_seg {
    double print_time, duration;
    double p0, c1, c2;
};

struct phase_export_params {
    double max_duration, min_duration; // longest and shortest piece, seconds
    double tolerance;                  // position units of the stepper (mm)
    double check_interval;             // seconds between check points
};


// Export the motion of sk in [start_time, end_time). Returns the number of
// pieces written to out (at most max). A piece never ends after end_time,
// except the rest piece of a range whose motion ends inside the window: it
// may reach up to params->min_duration past end_time. *next_time is the
// time the next call must start from: end_time when everything in the window
// was exported (the end of that rest piece if it reaches past end_time),
// otherwise the end of the last piece written (or start_time if none).
int phase_export_motion(struct stepper_kinematics *sk, double start_time
                        , double end_time
                        , const struct phase_export_params *params
                        , struct phase_export_seg *out, int max
                        , double *next_time);

#endif // phase_export.h
