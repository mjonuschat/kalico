// TMC phase stepping on STM32: TIM7 tick, and the SPI buses its frames share
//
// Copyright (C) 2026  Kalico contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "board/armcm_boot.h" // armcm_enable_irq
#include "board/irq.h" // irq_save
#include "board/misc.h" // timer_read_time
#include "command.h" // try_shutdown
#include "gpio.h" // struct spi_config
#include "internal.h" // enable_pclock
#include "phase_bus.h" // phase_chip_start
#include "phase_stepping.h" // phase_bus_try_send
#include "sched.h" // DECL_TASK

// Length of a 40-bit frame with its handling, in bit periods
#define PHASE_FRAME_BIT_PERIODS 45
// Minimum chip select high time between two frames
#define PHASE_CS_HIGH_TICKS timer_from_us(1)
// A frame not ended after this long (or four frame times on a slower bus)
// is cut off
#define PHASE_FRAME_TIMEOUT_TICKS timer_from_us(200)
#define PHASE_FRAME_TIMEOUT_FRAMES 4


/****************************************************************
 * Tick timer
 ****************************************************************/

void
TIM7_IRQHandler(void)
{
    TIM7->SR = 0;
    // Read back so the flag is clear before a short handler returns
    TIM7->SR;
    phase_stepping_tick();
}

void
phase_tick_start(uint32_t rate_hz)
{
    uint32_t base = (uint32_t)TIM7;
    if (!is_enabled_pclock(base))
        enable_pclock(base);
    // Timers run at twice the peripheral clock when it is divided
    uint32_t pclk = get_pclock_frequency(base);
    uint32_t tclk = CONFIG_CLOCK_FREQ / pclk > 1 ? pclk * 2 : pclk;
    uint32_t ticks = tclk / rate_hz;
    uint32_t prescaler = ticks / 0x10000 + 1;
    uint32_t reload = ticks / prescaler;
    if (reload < 2)
        reload = 2;

    TIM7->CR1 = 0;
    TIM7->DIER = 0;
    TIM7->PSC = prescaler - 1;
    TIM7->ARR = reload - 1;
    TIM7->CNT = 0;
    // URS: the UG event that loads PSC does not raise an interrupt
    TIM7->CR1 = TIM_CR1_URS;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0;
    TIM7->DIER = TIM_DIER_UIE;
    armcm_enable_irq(TIM7_IRQHandler, TIM7_IRQn, 1);
    TIM7->CR1 = TIM_CR1_URS | TIM_CR1_CEN;
}

void
phase_tick_stop(void)
{
    irqstatus_t flag = irq_save();
    TIM7->CR1 = 0;
    TIM7->DIER = 0;
    TIM7->SR = 0;
    NVIC_ClearPendingIRQ(TIM7_IRQn);
    irq_restore(flag);
}


/****************************************************************
 * SPI frames and bus lock
 ****************************************************************/

struct phase_bus {
    // bus and chip select of the frame in flight
    void *spi;
    struct gpio_out cs;
    // time chip select last went high
    uint32_t release_time;
    // time the frame in flight was started, and how long it may take
    uint32_t start_time, timeout_ticks;
    uint8_t locked, in_flight, faulted;
};

static struct phase_bus buses[PHASE_BUS_COUNT];

// Must not shut down: it runs in the tick irq and in shutdown handlers
static struct phase_bus *
lookup_bus(void *spi)
{
    return &buses[phase_chip_bus_index(spi)];
}

static int
cs_high_elapsed(struct phase_bus *b)
{
    return timer_read_time() - b->release_time >= PHASE_CS_HIGH_TICKS;
}

static struct task_wake bus_fault_wake;

// Complete the frame in flight if its transfer has ended. A frame that
// failed or did not end in time is cut off and faults the bus; returns 1
// then. Caller must disable irqs.
static int
frame_poll_timeout(void *spi, struct phase_bus *b)
{
    if (!b->in_flight)
        return 0;
    int ret = phase_chip_poll(spi);
    if (!ret && timer_read_time() - b->start_time < b->timeout_ticks)
        return 0;
    if (ret > 0) {
        gpio_out_write(b->cs, 1);
        phase_chip_finish(spi);
    } else {
        phase_chip_abort(spi, b->cs);
        b->faulted = 1;
    }
    b->in_flight = 0;
    b->release_time = timer_read_time();
    return ret <= 0;
}

// Shut down after a stalled frame, from task context
static void
shutdown_stalled_frame(void)
{
    try_shutdown("phase_stepper bus timeout");
}

// The tick and the frame irq must not shut down themselves: that would
// leave their irq active
static void
note_stalled_frame(void)
{
    phase_tick_stop();
    sched_wake_task(&bus_fault_wake);
}

void
phase_bus_fault_task(void)
{
    if (sched_check_wake(&bus_fault_wake))
        shutdown_stalled_frame();
}
DECL_TASK(phase_bus_fault_task);

void
phase_bus_irq(void *spi)
{
    irqstatus_t flag = irq_save();
    if (frame_poll_timeout(spi, lookup_bus(spi)))
        note_stalled_frame();
    irq_restore(flag);
}

uint32_t
phase_frame_ticks(struct spi_config c)
{
    return (PHASE_FRAME_BIT_PERIODS * phase_chip_bit_ticks(c)
            + PHASE_CS_HIGH_TICKS);
}

int
phase_bus_try_send(struct spi_config c, struct gpio_out cs
                   , const uint8_t frame[PHASE_FRAME_BYTES]
                   , uint32_t frame_ticks)
{
    struct phase_bus *b = lookup_bus(c.spi);
    irqstatus_t flag = irq_save();
    // The frame irq shares the tick's priority, so a finished frame may
    // not have been completed yet
    if (frame_poll_timeout(c.spi, b))
        note_stalled_frame();
    if (b->faulted || b->locked || b->in_flight) {
        irq_restore(flag);
        return 0;
    }
    while (!cs_high_elapsed(b))
        ;

    phase_chip_start(c, cs, frame);
    b->start_time = timer_read_time();
    b->spi = c.spi;
    b->cs = cs;
    b->in_flight = 1;
    uint32_t timeout = PHASE_FRAME_TIMEOUT_FRAMES * frame_ticks;
    if (timeout < PHASE_FRAME_TIMEOUT_TICKS)
        timeout = PHASE_FRAME_TIMEOUT_TICKS;
    b->timeout_ticks = timeout;
    irq_restore(flag);
    return 1;
}

void
phase_bus_lock(struct spi_config c)
{
    struct phase_bus *b = lookup_bus(c.spi);
    for (;;) {
        irqstatus_t flag = irq_save();
        // Poll instead of waiting for the irq: callers may have irqs off
        if (frame_poll_timeout(c.spi, b) && !flag)
            // irqs were enabled, so this is task context, not a shutdown
            // handler
            shutdown_stalled_frame();
        if (!b->in_flight && cs_high_elapsed(b)) {
            b->locked = 1;
            irq_restore(flag);
            return;
        }
        irq_restore(flag);
    }
}

int
phase_bus_locked_send(struct spi_config c, struct gpio_out cs
                      , const uint8_t frame[PHASE_FRAME_BYTES])
{
    struct phase_bus *b = lookup_bus(c.spi);
    if (b->faulted)
        return 0;
    uint8_t buf[PHASE_FRAME_BYTES];
    memcpy(buf, frame, sizeof(buf));
    spi_prepare(c);
    gpio_out_write(cs, 0);
    spi_transfer(c, 0, sizeof(buf), buf);
    gpio_out_write(cs, 1);
    b->release_time = timer_read_time();
    while (!cs_high_elapsed(b))
        ;
    return 1;
}

void
phase_bus_unlock(struct spi_config c)
{
    struct phase_bus *b = lookup_bus(c.spi);
    irqstatus_t flag = irq_save();
    b->release_time = timer_read_time();
    b->locked = 0;
    irq_restore(flag);
}

void
phase_bus_shutdown(void)
{
    uint32_t i;
    for (i = 0; i < PHASE_BUS_COUNT; i++) {
        struct phase_bus *b = &buses[i];
        while (b->in_flight)
            frame_poll_timeout(b->spi, b);
        // A shutdown abandons any task that held a lock
        b->locked = b->faulted = 0;
    }
}
