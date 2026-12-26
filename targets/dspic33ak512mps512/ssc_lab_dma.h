/* Lab-only SPI1 standard buffer, dedicated DMA0/1. Single caller.
 * DS70005591D Tables 13-2, 21-2, SPIxCON1 note 5. A receive event
 * drains the previous byte on channel 0 before channel 1 sends the next.
 * The first byte is written by the CPU, never a speculative dummy byte.
 * This offloads data movement, not the synchronous SSC completion wait. */
#ifndef SHAFT_DMA_H
#define SHAFT_DMA_H
#define LAB_DMA_MAX 35u
static volatile uint8_t rx_frame[LAB_DMA_MAX], tx_frame[LAB_DMA_MAX];
static volatile bool dma_tripped;

#ifndef SHAFT_DMA_MODEL
#define LAB_DMA_ADDRESS(x) ((uint32_t)(uintptr_t)(x))
void __attribute__((interrupt,no_auto_psv)) _BusErrorTrap(void)
{
    LAB_CS = 1;
    DMA0CH = 0;
    DMA1CH = 0;
    SPI1CON1bits.ON = 0;
    dma_tripped = true;
    if (INTCON3bits.DMABET) INTCON3bits.DMABET = 0;
    else for (;;) { } /* not a DMA bus fault */
}
#endif

static bool lab_dma_open(void)
{
    if (DMACONbits.ON || dma_tripped) return false;
    DMACONbits.PRIORITY = 0;
    DMACONbits.ON = 1;
    DMA0CH = 0;
    DMA1CH = 0;
    /* Both buffers are static. SFR accesses bypass the low RAM limit. */
    uint32_t a = LAB_DMA_ADDRESS(rx_frame), b = LAB_DMA_ADDRESS(tx_frame);
    DMALOW = a < b ? a : b;
    DMAHIGH = (a > b ? a : b) + LAB_DMA_MAX-1u;
    SPI1IMSKbits.SPIRBFEN = 1;
    return DMACONbits.ON && !DMACONbits.PRIORITY && SPI1IMSKbits.SPIRBFEN;
}

static mcu_hal_status_t lab_dma_exchange(const mcu_hal_spi_transfer_t *x,
                                         uint32_t start, uint32_t limit)
{
    if (x->length < 2 || x->length > LAB_DMA_MAX) return MCU_HAL_ERANGE;
    if (dma_tripped || !DMACONbits.ON || DMACONbits.PRIORITY ||
        DMA0CHbits.CHEN || DMA1CHbits.CHEN) return MCU_HAL_ESTATE;
    for (size_t i = 0; i < x->length; ++i) tx_frame[i] = x->tx ? x->tx[i] : x->fill_byte;
    DMA0CH = 0;
    DMA1CH = 0;
    DMA0STAT = 0;
    DMA1STAT = 0;
    _SPI1RXIF = 0;
    DMA0SRC = LAB_DMA_ADDRESS(&SPI1BUF);
    DMA0DST = LAB_DMA_ADDRESS(rx_frame);
    DMA1SRC = LAB_DMA_ADDRESS(tx_frame+1);
    DMA1DST = LAB_DMA_ADDRESS(&SPI1BUF);
    DMA0CNT = x->length;
    DMA1CNT = x->length-1;
    DMA0CHbits.DAMODE = 1;
    DMA1CHbits.SAMODE = 1;
    /* DS80001162F #2 requires RETEN for read fault detection. */
    DMA0CHbits.RETEN = 1;
    DMA1CHbits.RETEN = 1;
    DMA0SELbits.CHSEL = 6;
    DMA1SELbits.CHSEL = 6;
    if (lab_raw()-start >= limit) return MCU_HAL_ETIMEOUT;
    DMA0CHbits.CHEN = 1;
    DMA1CHbits.CHEN = 1;
    lab_write(tx_frame[0]);
    mcu_hal_status_t result;
    for (;;) {
        if (lab_raw()-start >= limit) { result = MCU_HAL_ETIMEOUT; break; }
        if (dma_tripped || lab_overrun() || ((DMA0STAT|DMA1STAT)&0x3c8u)) {
            result = MCU_HAL_EIO;
            break;
        }
        if (!clock_valid()) { result = MCU_HAL_ESTATE; break; }
        if (DMA0STATbits.DONE && DMA1STATbits.DONE && !lab_busy()) {
            result = (!DMA0CNT && !DMA1CNT && lab_empty()) ? MCU_HAL_OK : MCU_HAL_EIO;
            break;
        }
    }
    DMA0CH = 0;
    DMA1CH = 0;
    if (result == MCU_HAL_OK && x->rx)
        for (size_t i = 0; i < x->length; ++i) x->rx[i] = rx_frame[i];
    return result;
}
#endif
