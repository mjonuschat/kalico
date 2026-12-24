#ifndef __STM32_PHASE_BUS_H
#define __STM32_PHASE_BUS_H

#include <stdint.h> // uint32_t
#include "gpio.h" // struct spi_config
#include "phase_math.h" // PHASE_FRAME_BYTES

#define PHASE_BUS_COUNT 6

// Implemented by the chip file
// A number of its own for each bus, below PHASE_BUS_COUNT
uint32_t phase_chip_bus_index(void *spi);
// Clock ticks of one bit on the bus
uint32_t phase_chip_bit_ticks(struct spi_config c);
// Start a frame without waiting for it. Pulls cs low. Caller disables irqs.
void phase_chip_start(struct spi_config c, struct gpio_out cs
                      , const uint8_t frame[PHASE_FRAME_BYTES]);
// 0: in flight, 1: ended, -1: failed. Caller disables irqs.
int phase_chip_poll(void *spi);
// Leave the SPI ready for spi_prepare() after a frame that ended; cs is
// already high. Caller disables irqs.
void phase_chip_finish(void *spi);
// Cut off a frame that did not end and raise cs. Caller disables irqs.
void phase_chip_abort(void *spi, struct gpio_out cs);

// Implemented by phase_bus.c: called from the chip's end-of-frame irq
void phase_bus_irq(void *spi);

#endif // phase_bus.h
