// TMC phase stepping on STM32F4: SPI frames by DMA
//
// Copyright (C) 2026  Kalico contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "board/armcm_boot.h" // armcm_enable_irq
#include "board/misc.h" // timer_read_time
#include "compiler.h" // ARRAY_SIZE
#include "gpio.h" // struct spi_config
#include "internal.h" // get_pclock_frequency
#include "phase_bus.h" // phase_bus_irq
#include "sched.h" // DECL_INIT

// The SPI holds one byte, so DMA feeds a frame to it and takes the reply.
// The receive stream completes when the last byte is in.
struct dma_bus {
    SPI_TypeDef *spi;
    DMA_TypeDef *dma;
    DMA_Stream_TypeDef *rx, *tx;
    uint8_t rx_num, tx_num, channel;
};

static const struct dma_bus dma_buses[] = {
    { SPI1, DMA2, DMA2_Stream2, DMA2_Stream3, 2, 3, 3 },
    { SPI2, DMA1, DMA1_Stream3, DMA1_Stream4, 3, 4, 0 },
    { SPI3, DMA1, DMA1_Stream0, DMA1_Stream5, 0, 5, 0 },
#ifdef SPI4
    { SPI4, DMA2, DMA2_Stream0, DMA2_Stream1, 0, 1, 4 },
#endif
#ifdef SPI6
    { SPI6, DMA2, DMA2_Stream6, DMA2_Stream5, 6, 5, 1 },
#endif
};

// DMA reads and writes these after phase_chip_start() has returned
static uint8_t tx_mem[ARRAY_SIZE(dma_buses)][PHASE_FRAME_BYTES];
static uint8_t rx_mem[ARRAY_SIZE(dma_buses)][PHASE_FRAME_BYTES];

// spi_setup() only returns buses of the table, so the lookup always
// succeeds
uint32_t
phase_chip_bus_index(void *spi)
{
    uint32_t i;
    for (i = 0; i < ARRAY_SIZE(dma_buses) - 1; i++)
        if (dma_buses[i].spi == spi)
            break;
    return i;
}

// The flags of a stream, at its place in the status and clear registers
#define STREAM_FLAGS 0x3d
#define STREAM_ERRORS (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0)

static uint32_t
stream_shift(uint32_t num)
{
    static const uint8_t shifts[] = { 0, 6, 16, 22 };
    return shifts[num & 3];
}

static uint32_t
stream_status(DMA_TypeDef *dma, uint32_t num)
{
    uint32_t sr = num < 4 ? dma->LISR : dma->HISR;
    return (sr >> stream_shift(num)) & STREAM_FLAGS;
}

static void
stream_clear(DMA_TypeDef *dma, uint32_t num)
{
    uint32_t bits = STREAM_FLAGS << stream_shift(num);
    if (num < 4)
        dma->LIFCR = bits;
    else
        dma->HIFCR = bits;
}

static void
clear_both_streams(const struct dma_bus *db)
{
    stream_clear(db->dma, db->rx_num);
    stream_clear(db->dma, db->tx_num);
}

uint32_t
phase_chip_bit_ticks(struct spi_config c)
{
    uint32_t pclk = get_pclock_frequency((uint32_t)c.spi);
    uint32_t div = (c.spi_cr1 & SPI_CR1_BR_Msk) >> SPI_CR1_BR_Pos;
    return (CONFIG_CLOCK_FREQ / pclk) << (div + 1);
}

// Set both streams up for one frame and let them wait for the SPI
static void
arm_streams(uint32_t index)
{
    const struct dma_bus *db = &dma_buses[index];
    SPI_TypeDef *spi = db->spi;
    DMA_Stream_TypeDef *rx = db->rx, *tx = db->tx;
    uint32_t chsel = db->channel << DMA_SxCR_CHSEL_Pos;
    rx->PAR = tx->PAR = (uint32_t)&spi->DR;
    rx->M0AR = (uint32_t)rx_mem[index];
    tx->M0AR = (uint32_t)tx_mem[index];
    rx->NDTR = tx->NDTR = PHASE_FRAME_BYTES;
    rx->CR = (chsel | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE
              | DMA_SxCR_DMEIE);
    tx->CR = chsel | DMA_SxCR_MINC | DMA_SxCR_DIR_0;
    clear_both_streams(db);

    spi->CR2 |= SPI_CR2_RXDMAEN;
    rx->CR |= DMA_SxCR_EN;
    tx->CR |= DMA_SxCR_EN;
}

void
phase_chip_start(struct spi_config c, struct gpio_out cs
                 , const uint8_t frame[PHASE_FRAME_BYTES])
{
    uint32_t index = phase_chip_bus_index(c.spi);
    SPI_TypeDef *spi = c.spi;
    memcpy(tx_mem[index], frame, PHASE_FRAME_BYTES);

    // Set the clock idle level before selecting the driver
    spi_prepare(c);
    // Drop a byte left over and clear an overrun
    spi->DR;
    spi->SR;

    arm_streams(index);
    gpio_out_write(cs, 0);
    // Start only after chip select is low and both streams are armed
    spi->CR2 |= SPI_CR2_TXDMAEN;
}

int
phase_chip_poll(void *spi_reg)
{
    const struct dma_bus *db = &dma_buses[phase_chip_bus_index(spi_reg)];
    SPI_TypeDef *spi = db->spi;
    uint32_t rx_sr = stream_status(db->dma, db->rx_num);
    uint32_t tx_sr = stream_status(db->dma, db->tx_num);
    if ((rx_sr | tx_sr) & STREAM_ERRORS)
        return -1;
    if (!(rx_sr & DMA_LISR_TCIF0))
        return 0;
    // The last byte is in, but chip select may only rise once the SPI is
    // idle, which follows within a bit time
    struct spi_config c = { .spi = spi, .spi_cr1 = spi->CR1 };
    uint32_t end = timer_read_time() + phase_chip_bit_ticks(c);
    while ((spi->SR & (SPI_SR_TXE | SPI_SR_BSY)) != SPI_SR_TXE)
        if (!timer_is_before(timer_read_time(), end))
            return -1;
    return 1;
}

void
phase_chip_finish(void *spi_reg)
{
    const struct dma_bus *db = &dma_buses[phase_chip_bus_index(spi_reg)];
    SPI_TypeDef *spi = db->spi;
    db->rx->CR &= ~DMA_SxCR_EN;
    db->tx->CR &= ~DMA_SxCR_EN;
    // Leave SPI enabled to preserve its clock idle level
    spi->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    clear_both_streams(db);
}

void
phase_chip_abort(void *spi_reg, struct gpio_out cs)
{
    const struct dma_bus *db = &dma_buses[phase_chip_bus_index(spi_reg)];
    db->rx->CR &= ~DMA_SxCR_EN;
    db->tx->CR &= ~DMA_SxCR_EN;
    // A stream is only off once the controller says so
    while ((db->rx->CR | db->tx->CR) & DMA_SxCR_EN)
        ;
    gpio_out_write(cs, 1);
    // The SPI may be in the middle of a byte, where it cannot be disabled
    // in the regular way
    struct cline cl = lookup_clock_line((uint32_t)db->spi);
    *cl.rst = cl.bit;
    *cl.rst = 0;
    clear_both_streams(db);
}

void DMA2_Stream2_IRQHandler(void) { phase_bus_irq(SPI1); }
void DMA1_Stream3_IRQHandler(void) { phase_bus_irq(SPI2); }
void DMA1_Stream0_IRQHandler(void) { phase_bus_irq(SPI3); }
#ifdef SPI4
void DMA2_Stream0_IRQHandler(void) { phase_bus_irq(SPI4); }
#endif
#ifdef SPI6
void DMA2_Stream6_IRQHandler(void) { phase_bus_irq(SPI6); }
#endif

void
phase_chip_init(void)
{
    // enable_pclock() does not know the place of these two bits
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
    // Read back so the clocks run before a DMA register is written
    RCC->AHB1ENR;
    armcm_enable_irq(DMA2_Stream2_IRQHandler, DMA2_Stream2_IRQn, 1);
    armcm_enable_irq(DMA1_Stream3_IRQHandler, DMA1_Stream3_IRQn, 1);
    armcm_enable_irq(DMA1_Stream0_IRQHandler, DMA1_Stream0_IRQn, 1);
#ifdef SPI4
    armcm_enable_irq(DMA2_Stream0_IRQHandler, DMA2_Stream0_IRQn, 1);
#endif
#ifdef SPI6
    armcm_enable_irq(DMA2_Stream6_IRQHandler, DMA2_Stream6_IRQn, 1);
#endif
}
DECL_INIT(phase_chip_init);
