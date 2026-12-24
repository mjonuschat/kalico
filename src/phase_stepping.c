// TMC phase stepping: segment queues and the round-robin tick
//
// Copyright (C) 2026  Kalico contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "basecmd.h" // oid_alloc
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "phase_math.h" // phase_track_tick
#include "phase_stepping.h" // phase_stepping_tick
#include "sched.h" // DECL_SHUTDOWN
#include "spicmds.h" // spidev_transfer

struct phase_stepper {
    struct move_queue_head mq;
    struct phase_track track;
    struct spi_config spi_config;
    struct gpio_out cs;
    // clock ticks from send to chip select rising, at the real spi rate
    uint32_t frame_ticks;
    // singly linked list of running steppers
    struct phase_stepper *next_running;
    uint8_t oid, running, swap_coils;
    // The driver answers a datagram in the next one: the last datagram
    // the host sent, and whether the tick sent a frame after it
    uint8_t host_datagram[PHASE_FRAME_BYTES];
    uint8_t host_datagram_valid, frame_sent_since;
    // for a rising and a falling phase
    struct phase_correction corrections[2];
};

struct phase_move {
    struct move_node node;
    struct phase_segment seg;
};

static struct phase_stepper *running_list, *next_serviced;
static uint32_t tick_rate = 40000;
// Set by the tick; the shutdown runs from task context because a
// shutdown from the tick irq would leave that irq active
enum { MF_UNDERRUN = 1, MF_SEGMENT_GAP };
static uint8_t motion_fault;
static struct task_wake motion_fault_wake;

// Pop the first queued segment into the track (queue must not be empty)
static void
load_next_segment(struct phase_stepper *ps)
{
    irqstatus_t flag = irq_save();
    struct move_node *mn = move_queue_pop(&ps->mq);
    struct phase_move *m = container_of(mn, struct phase_move, node);
    phase_track_load(&ps->track, &m->seg);
    move_free(m);
    irq_restore(flag);
}

void
phase_stepping_tick(void)
{
    struct phase_stepper *ps = next_serviced ? next_serviced : running_list;
    if (!ps || motion_fault)
        return;
    next_serviced = ps->next_running;

    // Evaluate at the time the frame takes effect (chip select rising)
    uint32_t now = timer_read_time() + ps->frame_ticks;
    struct phase_track *tr = &ps->track;
    uint8_t frame[PHASE_FRAME_BYTES];
    int ret;
    for (;;) {
        if (!tr->have_seg && !move_queue_empty(&ps->mq))
            load_next_segment(ps);
        ret = phase_track_tick(tr, now, ps->corrections, frame);
        if (!(ret & PT_DONE))
            break;
        // tr->seg still holds the segment that just finished
        struct move_node *next = move_queue_first(&ps->mq);
        if (next && container_of(next, struct phase_move, node)->seg.clock
                    == tr->seg.clock + tr->seg.duration)
            continue;
        if (!phase_segment_ends_at_rest(&tr->seg)) {
            motion_fault = next ? MF_SEGMENT_GAP : MF_UNDERRUN;
            phase_tick_stop();
            sched_wake_task(&motion_fault_wake);
            return;
        }
        if (!next)
            break;
    }

    if (ret & PT_SEND && phase_bus_try_send(ps->spi_config, ps->cs, frame
                                            , ps->frame_ticks)) {
        phase_track_sent(tr);
        ps->frame_sent_since = 1;
    }
}

void
command_config_phase_stepper(uint32_t *args)
{
    struct phase_stepper *ps = oid_alloc(
        args[0], command_config_phase_stepper, sizeof(*ps));
    struct spidev_s *spi = spidev_oid_lookup(args[1]);
    if (!spidev_get_hardware(spi, &ps->spi_config, &ps->cs))
        shutdown("phase_stepper needs hardware spi with cs pin");
    ps->oid = args[0];
    ps->frame_ticks = phase_frame_ticks(ps->spi_config);
    // The tick sends one frame per period. Leave room for the host's
    // datagrams. The rate is set before the steppers are configured.
    if (ps->frame_ticks > CONFIG_CLOCK_FREQ / tick_rate * 4 / 5)
        shutdown("phase_stepper tick rate too high for spi rate");
    ps->swap_coils = !!args[2];
    spidev_set_phase_stepper(spi, ps);
    move_queue_setup(&ps->mq, sizeof(struct phase_move));
}
DECL_COMMAND(command_config_phase_stepper,
             "config_phase_stepper oid=%c spi_oid=%c swap_coils=%c");

void
command_phase_stepping_set_rate(uint32_t *args)
{
    uint32_t rate = args[0];
    if (!rate)
        shutdown("phase_stepping invalid rate");
    tick_rate = rate;
}
DECL_COMMAND(command_phase_stepping_set_rate, "phase_stepping_set_rate rate=%u");

static struct phase_stepper *
phase_stepper_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_phase_stepper);
}

void
command_phase_stepper_set_correction(uint32_t *args)
{
    struct phase_stepper *ps = phase_stepper_lookup(args[0]);
    uint8_t dir = args[1];
    uint32_t offset = args[2];
    uint8_t data_len = args[3];
    uint8_t *data = command_decode_ptr(args[4]);
    uint32_t count = data_len / 2;
    if (dir > 1 || data_len & 1 || offset + count > PHASE_UNITS)
        shutdown("phase_stepper correction out of range");
    int16_t *table = ps->corrections[dir].table;
    uint32_t i;
    for (i = 0; i < count; i++)
        table[offset + i] = (int16_t)(data[2*i] | (data[2*i + 1] << 8));
}
DECL_COMMAND(command_phase_stepper_set_correction,
             "phase_stepper_set_correction oid=%c dir=%c offset=%hu data=%*s");

// A correction in addition to the table that fades out with speed
void
command_phase_stepper_set_fade(uint32_t *args)
{
    struct phase_stepper *ps = phase_stepper_lookup(args[0]);
    uint8_t dir = args[1];
    struct phase_fade fade = {
        .harmonic = args[2], .mag = args[3], .phase = args[4],
        .full = args[5], .zero = args[6], .slope = args[7],
    };
    if (dir > 1 || fade.mag > INT16_MAX
        || (fade.mag && fade.full >= fade.zero))
        shutdown("phase_stepper fade out of range");
    irqstatus_t flag = irq_save();
    ps->corrections[dir].fade = fade;
    irq_restore(flag);
}
DECL_COMMAND(command_phase_stepper_set_fade,
             "phase_stepper_set_fade oid=%c dir=%c harmonic=%c mag=%hu"
             " phase=%hu full=%u zero=%u slope=%u");

void
command_phase_stepper_start(uint32_t *args)
{
    struct phase_stepper *ps = phase_stepper_lookup(args[0]);
    if (ps->running || !move_queue_empty(&ps->mq))
        shutdown("phase_stepper start while active");
    // Not on the running list, so the tick does not touch it yet
    phase_track_init(&ps->track, args[1], ps->swap_coils);

    // Preload frame: the currents for the start position. Sent outside
    // spidev_transfer() so it is not taken for a host datagram; the next
    // transfer whose reply the host reads repeats the host's last one.
    uint8_t frame[PHASE_FRAME_BYTES];
    int ret = phase_track_tick(&ps->track, timer_read_time()
                               , ps->corrections, frame);
    if (ret & PT_SEND) {
        phase_bus_lock(ps->spi_config);
        if (phase_bus_locked_send(ps->spi_config, ps->cs, frame)) {
            phase_track_sent(&ps->track);
            ps->frame_sent_since = 1;
        }
        phase_bus_unlock(ps->spi_config);
    }

    irq_disable();
    ps->running = 1;
    int first = !running_list;
    ps->next_running = running_list;
    running_list = ps;
    if (first)
        phase_tick_start(tick_rate);
    irq_enable();
}
DECL_COMMAND(command_phase_stepper_start,
             "phase_stepper_start oid=%c pos=%u");

void
command_queue_phase_segment(uint32_t *args)
{
    struct phase_stepper *ps = phase_stepper_lookup(args[0]);
    if (!ps->running)
        shutdown("phase_stepper not running");
    struct phase_move *m = move_alloc();
    m->seg.clock = args[1];
    m->seg.duration = args[2];
    m->seg.inv = args[3];
    m->seg.shift = args[4];
    m->seg.p0 = args[5];
    m->seg.c1 = args[6];
    m->seg.c2 = args[7];

    irq_disable();
    if (move_queue_empty(&ps->mq) && !ps->track.have_seg
        && timer_is_before(m->seg.clock, timer_read_time()))
        shutdown("phase_stepper segment in past");
    move_queue_push(&m->node, &ps->mq);
    irq_enable();
}
DECL_COMMAND(command_queue_phase_segment,
             "queue_phase_segment oid=%c clock=%u duration=%u inv=%u shift=%c"
             " p0=%u c1=%i c2=%i");

void
phase_stepper_host_transfer(struct phase_stepper *ps, uint8_t receive_data
                            , uint8_t data_len, const uint8_t *data)
{
    // The bus lock keeps the tick from sending until the reply is in
    uint8_t frame_sent_since = ps->frame_sent_since;
    ps->frame_sent_since = 0;
    // Only a transfer whose reply the host reads needs the request repeated
    if (receive_data && frame_sent_since && ps->host_datagram_valid
        && !sched_is_shutdown())
        phase_bus_locked_send(ps->spi_config, ps->cs, ps->host_datagram);
    ps->host_datagram_valid = data_len == sizeof(ps->host_datagram);
    if (ps->host_datagram_valid)
        memcpy(ps->host_datagram, data, sizeof(ps->host_datagram));
}

void
command_phase_stepper_stop(uint32_t *args)
{
    struct phase_stepper *ps = phase_stepper_lookup(args[0]);
    irq_disable();
    // The tick retires a finished segment only when it next services
    // this stepper
    struct phase_track *tr = &ps->track;
    if (!move_queue_empty(&ps->mq)
        || (tr->have_seg && timer_is_before(
                timer_read_time(), tr->seg.clock + tr->seg.duration)))
        shutdown("phase_stepper stop while moving");
    if (tr->have_seg && !phase_segment_ends_at_rest(&tr->seg))
        shutdown("phase_stepper underrun");
    tr->have_seg = 0;
    if (ps->running) {
        ps->running = 0;
        struct phase_stepper **pp = &running_list;
        while (*pp != ps)
            pp = &(*pp)->next_running;
        *pp = ps->next_running;
        if (next_serviced == ps)
            next_serviced = ps->next_running;
        ps->next_running = NULL;
        if (!running_list)
            phase_tick_stop();
    }
    irq_enable();
    // Wait for a frame of this stepper that may still be in flight
    phase_bus_lock(ps->spi_config);
    phase_bus_unlock(ps->spi_config);
    sendf("phase_stepper_stopped oid=%c", ps->oid);
}
DECL_COMMAND(command_phase_stepper_stop, "phase_stepper_stop oid=%c");

void
phase_stepping_motion_fault_task(void)
{
    if (!sched_check_wake(&motion_fault_wake))
        return;
    if (motion_fault == MF_SEGMENT_GAP)
        shutdown("phase_stepper segment gap");
    if (motion_fault)
        shutdown("phase_stepper underrun");
}
DECL_TASK(phase_stepping_motion_fault_task);

void
phase_stepping_shutdown(void)
{
    phase_tick_stop();
    motion_fault = 0;
    running_list = next_serviced = NULL;
    uint8_t i;
    struct phase_stepper *ps;
    foreach_oid(i, ps, command_config_phase_stepper) {
        ps->running = 0;
        ps->next_running = NULL;
        ps->track.have_seg = 0;
        move_queue_clear(&ps->mq);
    }
}
DECL_SHUTDOWN(phase_stepping_shutdown);
