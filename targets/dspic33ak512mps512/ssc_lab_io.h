/* Single foreground owner. The target and the register model supply the
 * same raw timer, status and byte accessors. No target SFRs in host tests. */
#ifndef SSC_LAB_IO_H
#define SSC_LAB_IO_H
#if LAB_SPI_MHZ == 2
#define LAB_FP_MHZ 4u
#elif LAB_SPI_MHZ == 8 || LAB_SPI_MHZ == 12 || LAB_SPI_MHZ == 16 || LAB_SPI_MHZ == 24
#define LAB_FP_MHZ 96u
#else
#error "Unsupported SPI1 PPS clock"
#endif
/* CLKGEN9 uses FRC/2 or PLL1/2, numerically equal to FP. */
#define LAB_SPI_INPUT_MHZ (LAB_SPI_MHZ == 2 ? 4u : 96u)
#define LAB_BRG (LAB_SPI_INPUT_MHZ/(2u*LAB_SPI_MHZ) - 1u)
#define LAB_RAW_PER_TICK (LAB_FP_MHZ/4u)
_Static_assert(2u*(LAB_BRG+1u)*LAB_SPI_MHZ == LAB_SPI_INPUT_MHZ, "fractional SCK");

/* T1 counts FP/8. Retain the fractional part across reads and raw counter
 * wrap. Service more often than one counter period (358 s at 12 MHz). */
static uint32_t raw_epoch, hal_ticks;
static mcu_hal_tick_t now(void)
{
    uint32_t n = (lab_raw() - raw_epoch)/LAB_RAW_PER_TICK;
    raw_epoch += n*LAB_RAW_PER_TICK;
    hal_ticks += n;
    return hal_ticks;
}

/* A fixed, read-only probe before PDI writes. Wait for the first valid
 * BYTE_TEST, then reject even one bad word. One budget includes power-up. */
static mcu_hal_status_t lab_probe(const mcu_hal_lan9253_t *esc,
                                  volatile uint32_t *passed,
                                  volatile uint32_t *duration)
{
    const uint32_t start = lab_raw(), limit = 500000u*LAB_RAW_PER_TICK;
    uint32_t value, begin = start;
    bool ready = false;
    *passed = *duration = 0;
    while (*passed < 256u) {
        mcu_hal_status_t rc = mcu_hal_lan9253_reg_read32(esc, LAN9253_REG_BYTE_TEST, &value);
        if (rc) return rc;
        uint32_t end = lab_raw();
        if (end - start >= limit) return MCU_HAL_ETIMEOUT;
        if (!ready) {
            ready = value == LAN9253_BYTE_TEST_MAGIC;
            begin = end;
            continue;
        }
        if (value != LAN9253_BYTE_TEST_MAGIC) return MCU_HAL_EIO;
        ++*passed;
        *duration = end - begin;
    }
    return MCU_HAL_OK;
}

#ifndef SHAFT_DMA
/* In 8-bit enhanced mode both FIFOs hold four bytes. Limit in-flight
 * bytes even if all queued words complete before the CPU gets another turn.
 * The deadline covers the entire frame including the trailing clock. */
static mcu_hal_status_t lab_exchange(const mcu_hal_spi_transfer_t *x,
                                     uint32_t start, uint32_t limit)
{
    size_t sent = 0, received = 0;
    do {
        if (lab_raw() - start >= limit) return MCU_HAL_ETIMEOUT;
        if (lab_overrun()) return MCU_HAL_EIO;
        size_t previous = received;
        while (sent < x->length && sent-received < 4 && !lab_full()) {
            lab_write(x->tx ? x->tx[sent] : x->fill_byte);
            ++sent;
        }
        while (received < sent && !lab_empty()) {
            uint8_t b = lab_read();
            if (x->rx) x->rx[received] = b;
            ++received;
        }
        if (received == previous && !clock_valid()) return MCU_HAL_ESTATE;
    } while (received < x->length || lab_busy());
    if (lab_raw() - start >= limit) return MCU_HAL_ETIMEOUT;
    if (lab_overrun() || !lab_empty()) return MCU_HAL_EIO;
    return clock_valid() ? MCU_HAL_OK : MCU_HAL_ESTATE;
}
#endif
#endif
