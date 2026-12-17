/* Exercise the same bounded byte pump and time conversion as SPI1.
 * This is a four-slot register model, with no wire timing assumptions. */
#include "mcu_hal/spi.h"
#include "mcu_hal/ethercat.h"
#include <assert.h>
#include <string.h>

static uint8_t fifo[4], wire[35];
static unsigned queued, written, drained, peak;
static uint32_t timer;
enum fault { NORMAL, TX_STUCK, RX_STUCK, OVERRUN, NO_CLOCK, BUSY, DELAY };
static enum fault fault;
static uint32_t lab_raw(void) { return timer++; }
static bool clock_valid(void) { return fault != NO_CLOCK; }
static bool lab_full(void) { return fault == TX_STUCK || fault == NO_CLOCK; }
static bool lab_empty(void) { return !queued || fault == RX_STUCK || (fault == DELAY && timer%3); }
static bool lab_overrun(void) { return fault == OVERRUN && written >= 2; }
static bool lab_busy(void) { return fault == BUSY; }
static void lab_write(uint8_t b)
{
    assert(queued < 4 && written < sizeof(wire));
    wire[written] = b;
    fifo[written++%4] = b ^ 0xa5;
    if (++queued > peak) peak = queued;
}
static uint8_t lab_read(void)
{
    assert(queued);
    --queued;
    return fifo[drained++%4];
}
#include "ssc_lab_io.h"

static mcu_hal_status_t run(enum fault f, mcu_hal_spi_transfer_t *x, uint32_t budget)
{
    fault = f;
    timer = UINT32_MAX - 2u;
    written = drained = queued = peak = 0;
    return lab_exchange(x, timer, budget);
}

static unsigned reads, corrupt, fail;
mcu_hal_status_t mcu_hal_lan9253_reg_read32(const mcu_hal_lan9253_t *esc,
                                            uint16_t addr, uint32_t *value)
{
    assert(esc->spi_bus == 0 && addr == LAN9253_REG_BYTE_TEST);
    ++reads;
    *value = reads < 4 || reads == corrupt ? 0 : LAN9253_BYTE_TEST_MAGIC;
    timer += 10;
    return reads == fail ? MCU_HAL_ETIMEOUT : MCU_HAL_OK;
}

static void test_probe(void)
{
    const mcu_hal_lan9253_t esc = {0};
    uint32_t passed, duration;
    timer = UINT32_MAX - 97;
    assert(!lab_probe(&esc, &passed, &duration));
    assert(reads == 260 && passed == 256 && duration == 256*11);
    for (unsigned i = 5; i <= 260; ++i) {
        reads = 0;
        corrupt = i;
        assert(lab_probe(&esc, &passed, &duration) == MCU_HAL_EIO);
        assert(passed == i-5 && reads == i);
    }
    reads = 0;
    fail = 6;
    assert(lab_probe(&esc, &passed, &duration) == MCU_HAL_ETIMEOUT && passed == 1);
}

int main(void)
{
    test_probe();
    assert(LAB_BRG == EXPECT_BRG);
    assert(LAB_RAW_PER_TICK == EXPECT_SCALE);
    raw_epoch = UINT32_MAX - 1;
    hal_ticks = UINT32_MAX;
    for (unsigned n = 0; n < EXPECT_SCALE*10u; ++n) {
        timer = UINT32_MAX - 1 + n;
        assert(now() == UINT32_MAX + n/EXPECT_SCALE);
    }
    uint8_t tx[35], rx[35];
    for (unsigned i = 0; i < sizeof(tx); ++i) tx[i] = (uint8_t)(11*i);
    mcu_hal_spi_transfer_t x = {tx, rx, 1, 0xff};
    for (unsigned pattern = 0; pattern < 4; ++pattern) {
        x.tx = pattern & 1 ? NULL : tx;
        x.rx = pattern & 2 ? NULL : rx;
        for (x.length = 1; x.length <= sizeof(tx); ++x.length) {
            memset(rx, 0, sizeof(rx));
            assert(run(DELAY, &x, 100) == MCU_HAL_OK);
            assert(peak == (x.length < 4 ? x.length : 4));
            assert(!queued && drained == x.length && written == x.length);
            for (unsigned i = 0; i < written; ++i) {
                assert(wire[i] == (x.tx ? tx[i] : x.fill_byte));
                assert(rx[i] == (x.rx ? (wire[i] ^ 0xa5) : 0));
            }
        }
    }
    x.length = sizeof(tx);
    assert(run(TX_STUCK, &x, 20) == MCU_HAL_ETIMEOUT && written == 0);
    assert(run(RX_STUCK, &x, 20) == MCU_HAL_ETIMEOUT && written == 4);
    assert(run(BUSY, &x, 20) == MCU_HAL_ETIMEOUT && drained == x.length);
    assert(run(OVERRUN, &x, 20) == MCU_HAL_EIO);
    assert(run(NO_CLOCK, &x, 20) == MCU_HAL_ESTATE);
    assert(run(NORMAL, &x, 9) == MCU_HAL_ETIMEOUT && drained == x.length);
    assert(run(NORMAL, &x, 10) == MCU_HAL_OK);
}
