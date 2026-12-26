/* Optional laboratory PDI for LAN9253 PDI_SELECT=0x82. DS00003421B
 * 9.2.5.2, 9.3.2, 11.13. No legacy ESM owner or MAC register writes.
 * The SPI adapter provides the initial read wait and write recovery. */
#include "mcu_hal/ethercat.h"
#include "mcu_hal/spi.h"
#include <string.h>
#if !defined(SHAFT_DIRECT) || !defined(MCU_HAL_VIRTUAL_AXES)
#error "Offline virtual-axis build only"
#endif

static mcu_hal_status_t remaining(const mcu_hal_deadline_t *dl)
{
    bool expired;
    mcu_hal_status_t rc = mcu_hal_deadline_expired(dl, &expired);
    return rc ? rc : (expired ? MCU_HAL_ETIMEOUT : MCU_HAL_OK);
}

mcu_hal_status_t mcu_hal_lan9253_reg_read32(const mcu_hal_lan9253_t *esc,
                                             uint16_t addr, uint32_t *value)
{
    if (!esc || !value) return MCU_HAL_EINVAL;
    if (addr != LAN9253_REG_BYTE_TEST && addr != LAN9253_REG_HW_CFG)
        return MCU_HAL_ENOTSUP;
    uint8_t tx[] = {3, 0x30, (uint8_t)addr, 0, 0, 0, 255}, rx[7];
    mcu_hal_spi_transfer_t x = {tx, rx, sizeof(tx), 0};
    mcu_hal_status_t rc = mcu_hal_spi_transfer(esc->spi_bus, &x);
    if (!rc) *value = (uint32_t)rx[3] | (uint32_t)rx[4]<<8 |
                      (uint32_t)rx[5]<<16 | (uint32_t)rx[6]<<24;
    return rc;
}

static mcu_hal_status_t core_transfer(mcu_hal_lan9253_t *esc,
    const mcu_hal_deadline_t *dl, uint16_t address, uint8_t *out,
    const uint8_t *in, size_t length)
{
    do {
        /* 0Bh counts payload only. One default dummy + leading DWORD pad.
         * 02h uses BYTE buffering and increments by one. Both fit 35 B. */
        size_t n = length > 26 ? 26 : length;
        size_t header = out ? 5u + (address & 3u) : 3u;
        uint8_t tx[34] = {out ? 11 : 2, 0x40u | (address >> 8), (uint8_t)address};
        uint8_t rx[34];
        if (out) tx[3] = (uint8_t)n;
        else memcpy(tx + header, in, n);
        mcu_hal_spi_transfer_t x = {tx, out ? rx : NULL, header + n, 0};
        mcu_hal_status_t rc = remaining(dl);
        if (!rc) rc = mcu_hal_spi_transfer(esc->spi_bus, &x);
        if (!rc) rc = remaining(dl);
        if (rc) {
            esc->initialized = esc->wdt_ok = false;
            esc->al_state = ECAT_AL_STATE_INIT;
            memset(&esc->rxpdo, 0, sizeof(esc->rxpdo));
            return rc;
        }
        if (out) { memcpy(out, rx + header, n); out += n; }
        else in += n;
        address += n;
        length -= n;
    } while (length);
    return MCU_HAL_OK;
}

static mcu_hal_status_t access_core(mcu_hal_lan9253_t *esc,
    uint16_t a, uint8_t *out, const uint8_t *in, size_t n)
{
    if (!esc || !esc->initialized) return MCU_HAL_ESTATE;
    if ((!out && !in) || !n) return MCU_HAL_EINVAL;
    if (a >= 0x2000u || n > (a < 0x1000u ? 0x1000u : 0x2000u) - a)
        return MCU_HAL_ERANGE;
    mcu_hal_deadline_t dl;
    mcu_hal_status_t rc = mcu_hal_deadline_start(&dl, esc->csr_timeout_ticks);
    if (rc) { esc->initialized = false; return rc; }
    return core_transfer(esc, &dl, a, out, in, n);
}

mcu_hal_status_t mcu_hal_lan9253_pdi_read(mcu_hal_lan9253_t *esc,
    uint16_t a, uint8_t *p, size_t n) { return access_core(esc, a, p, NULL, n); }
mcu_hal_status_t mcu_hal_lan9253_pdi_write(mcu_hal_lan9253_t *esc,
    uint16_t a, const uint8_t *p, size_t n) { return access_core(esc, a, NULL, p, n); }

mcu_hal_status_t mcu_hal_lan9253_pdi_open(mcu_hal_lan9253_t *esc, uint8_t bus,
                                          mcu_hal_tick_t timeout)
{
    if (!esc) return MCU_HAL_EINVAL;
    memset(esc, 0, sizeof(*esc));
    if (!mcu_hal_timeout_is_valid(timeout)) return MCU_HAL_EINVAL;
    esc->spi_bus = bus;
    esc->csr_timeout_ticks = timeout;
    esc->al_state = ECAT_AL_STATE_INIT;
    mcu_hal_deadline_t dl;
    mcu_hal_status_t rc = mcu_hal_deadline_start(&dl, timeout);
    uint32_t v;
    for (unsigned i = 0; i < 2; ++i) {
        do {
            if (!rc) rc = remaining(&dl);
            if (!rc) rc = mcu_hal_lan9253_reg_read32(esc,
                i ? LAN9253_REG_HW_CFG : LAN9253_REG_BYTE_TEST, &v);
            if (rc) return rc;
        } while (i ? !(v & LAN9253_HW_CFG_READY_BIT) : v != LAN9253_BYTE_TEST_MAGIC);
    }
    uint8_t mode;
    rc = core_transfer(esc, &dl, 0x140, &mode, NULL, 1);
    if (rc) return rc;
    if (mode != 0x82) return MCU_HAL_ENOTSUP;
    esc->initialized = true;
    return MCU_HAL_OK;
}
