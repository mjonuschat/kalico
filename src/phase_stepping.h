#ifndef __PHASE_STEPPING_H
#define __PHASE_STEPPING_H

#include <stdint.h> // uint32_t
#include "board/gpio.h" // struct spi_config
#include "phase_math.h" // PHASE_FRAME_BYTES

// Implemented by the board backend
void phase_tick_start(uint32_t rate_hz);
void phase_tick_stop(void);
// Clock ticks from send to chip select rising; called at config time
uint32_t phase_frame_ticks(struct spi_config c);
// Try to send one frame. Sends nothing and returns 0 when the bus is
// faulted, locked or has a frame in flight; waits out what is left of the
// chip-select high time. frame_ticks (from phase_frame_ticks()) sets the
// timeout of the frame. Never calls shutdown().
int phase_bus_try_send(struct spi_config c, struct gpio_out cs
                       , const uint8_t frame[PHASE_FRAME_BYTES]
                       , uint32_t frame_ticks);
// Blocking lock for task context; waits for a frame in flight and the high
// time. Also works with irqs disabled (shutdown handlers). A frame that
// does not end in time is cut off and faults the bus until the next
// shutdown. With irqs enabled this also shuts down.
void phase_bus_lock(struct spi_config c);
void phase_bus_unlock(struct spi_config c);
// Send one frame as its own chip select cycle, followed by the chip-select
// high time. Caller holds the bus lock. Sends nothing and returns 0 when the
// bus is faulted.
int phase_bus_locked_send(struct spi_config c, struct gpio_out cs
                          , const uint8_t frame[PHASE_FRAME_BYTES]);
// Called first by spidev_shutdown(), with irqs disabled: finish every frame
// in flight, or cut it off if it does not end in time, and free every bus.
void phase_bus_shutdown(void);

// Implemented by phase_stepping.c, called from the tick interrupt
void phase_stepping_tick(void);
// Called by spidev_transfer() with the bus lock held, before a transfer
// on the spidev of a phase stepper
struct phase_stepper;
void phase_stepper_host_transfer(struct phase_stepper *ps
                                 , uint8_t receive_data, uint8_t data_len
                                 , const uint8_t *data);

#endif // phase_stepping.h
