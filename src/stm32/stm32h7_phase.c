// TMC phase stepping on STM32H7: SPI frames through the transmit FIFO
//
// Copyright (C) 2026  Kalico contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "board/armcm_boot.h" // armcm_enable_irq
#include "board/io.h" // writeb
#include "compiler.h" // ARRAY_SIZE
#include "gpio.h" // struct spi_config
#include "internal.h" // get_pclock_frequency
#include "phase_bus.h" // phase_bus_irq
#include "sched.h" // DECL_INIT

// Largest SPI FIFO on the H7, in bytes
#define PHASE_SPI_FIFO_BYTES 16

static SPI_TypeDef * const bus_regs[] = { SPI1, SPI2, SPI3, SPI4, SPI5, SPI6 };

// spi_setup() only returns SPI1..SPI6, so the lookup always succeeds
uint32_t
phase_chip_bus_index(void *spi)
{
    uint32_t i;
    for (i = 0; i < ARRAY_SIZE(bus_regs) - 1; i++)
        if (bus_regs[i] == spi)
            break;
    return i;
}

uint32_t
phase_chip_bit_ticks(struct spi_config c)
{
    // SPI clock is the kernel clock divided by 2 << div (see spi_setup)
    uint32_t pclk = get_pclock_frequency((uint32_t)c.spi);
    return (CONFIG_CLOCK_FREQ / pclk) << (c.div + 1);
}

void
phase_chip_start(struct spi_config c, struct gpio_out cs
                 , const uint8_t frame[PHASE_FRAME_BYTES])
{
    SPI_TypeDef *spi = c.spi;
    spi_prepare(c);
    spi->CR2 = PHASE_FRAME_BYTES << SPI_CR2_TSIZE_Pos;
    gpio_out_write(cs, 0);
    spi->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
    uint32_t i;
    for (i = 0; i < PHASE_FRAME_BYTES; i++)
        writeb((void *)&spi->TXDR, frame[i]);
    spi->IER = SPI_IER_EOTIE;
    spi->CR1 = SPI_CR1_SSI | SPI_CR1_CSTART | SPI_CR1_SPE;
}

int
phase_chip_poll(void *spi_reg)
{
    SPI_TypeDef *spi = spi_reg;
    return !!(spi->SR & SPI_SR_EOT);
}

void
phase_chip_finish(void *spi_reg)
{
    SPI_TypeDef *spi = spi_reg;
    // Drop the unread receive data so the next transfer starts clean
    uint32_t i;
    for (i = 0; i < PHASE_SPI_FIFO_BYTES && spi->SR & SPI_SR_RXP; i++)
        readb((void *)&spi->RXDR);
    spi->IFCR = 0xFFFFFFFF;
    spi->IER = 0;
    spi->CR1 = SPI_CR1_SSI;
}

void
phase_chip_abort(void *spi, struct gpio_out cs)
{
    gpio_out_write(cs, 1);
    phase_chip_finish(spi);
}

void SPI1_IRQHandler(void) { phase_bus_irq(SPI1); }
void SPI2_IRQHandler(void) { phase_bus_irq(SPI2); }
void SPI3_IRQHandler(void) { phase_bus_irq(SPI3); }
void SPI4_IRQHandler(void) { phase_bus_irq(SPI4); }
void SPI5_IRQHandler(void) { phase_bus_irq(SPI5); }
void SPI6_IRQHandler(void) { phase_bus_irq(SPI6); }

void
phase_chip_init(void)
{
    armcm_enable_irq(SPI1_IRQHandler, SPI1_IRQn, 1);
    armcm_enable_irq(SPI2_IRQHandler, SPI2_IRQn, 1);
    armcm_enable_irq(SPI3_IRQHandler, SPI3_IRQn, 1);
    armcm_enable_irq(SPI4_IRQHandler, SPI4_IRQn, 1);
    armcm_enable_irq(SPI5_IRQHandler, SPI5_IRQn, 1);
    armcm_enable_irq(SPI6_IRQHandler, SPI6_IRQn, 1);
}
DECL_INIT(phase_chip_init);
