/* Exercise the target adapter, with explicit simulated receive events.
 * Verifies programming intent and termination, not bus arbitration timing. */
#include "mcu_hal/spi.h"
#include <assert.h>
#include <string.h>

#define SHAFT_DMA_MODEL
#define LAB_DMA_ADDRESS(x) ((uint32_t)(uintptr_t)(x))
static struct { unsigned ON, PRIORITY; } DMACONbits;
static struct { unsigned SPIRBFEN; } SPI1IMSKbits;
static struct { unsigned CHSEL; } DMA0SELbits, DMA1SELbits;
static union {
    uint32_t word;
    struct { unsigned CHEN:1, RETEN:1, DAMODE:2, SAMODE:2; } bits;
} ch[2];
#define DMA0CH ch[0].word
#define DMA1CH ch[1].word
#define DMA0CHbits ch[0].bits
#define DMA1CHbits ch[1].bits
static union {
    uint32_t word;
    struct { unsigned pad:5, DONE:1; } bits;
} status_regs[2];
#define DMA0STAT status_regs[0].word
#define DMA1STAT status_regs[1].word
#define DMA0STATbits status_regs[0].bits
#define DMA1STATbits status_regs[1].bits
static uint32_t DMALOW, DMAHIGH, SPI1BUF, _SPI1RXIF, timer;
static uint32_t DMA0SRC, DMA0DST, DMA1SRC, DMA1DST, DMA0CNT, DMA1CNT;
static unsigned fault, expected;

static uint32_t lab_raw(void) { return timer++; }
static bool clock_valid(void) { return fault!=1; }
static bool lab_overrun(void) { return fault==2; }
static bool lab_empty(void) { return fault!=3; }
static bool lab_busy(void) { return fault==4; }
static void lab_write(uint8_t b);

#include "ssc_lab_dma.h"

static void lab_write(uint8_t b)
{
    assert(DMA0CHbits.CHEN && DMA1CHbits.CHEN && !DMA0STAT && !DMA1STAT);
    assert(DMA0CHbits.RETEN && DMA1CHbits.RETEN && !_SPI1RXIF);
    assert(DMA0CHbits.DAMODE==1 && DMA1CHbits.SAMODE==1);
    assert(!DMA0CHbits.SAMODE && !DMA1CHbits.DAMODE);
    assert(DMA0SRC==LAB_DMA_ADDRESS(&SPI1BUF) && DMA1DST==DMA0SRC);
    assert(DMA0DST==LAB_DMA_ADDRESS(rx_frame) && DMA1SRC==LAB_DMA_ADDRESS(tx_frame+1));
    assert(DMA0DST>=DMALOW && DMA1SRC>DMALOW);
    assert(DMA0DST+expected-1<=DMAHIGH && DMA1SRC+expected-2<=DMAHIGH);
    assert(DMA0SELbits.CHSEL==6 && DMA1SELbits.CHSEL==6);
    assert(DMA0CNT==expected && DMA1CNT==expected-1 && b==tx_frame[0]);
    if (fault==5) return;
    for (unsigned i=0; i<expected; ++i) {
        rx_frame[i] = b^0xcc;
        --DMA0CNT;
        if (DMA1CNT) { b = tx_frame[i+1]; --DMA1CNT; }
    }
    DMA0STATbits.DONE = 1;
    DMA1STATbits.DONE = fault!=6;
    if (fault==7) DMA0STAT |= 0x100;
    if (fault==8) DMA1STAT |= 8;
    if (fault==9) DMA0CNT = 1;
    if (fault==10) dma_tripped = true;
}

int main(void)
{
    uint8_t tx[35],rx[35];
    for (unsigned j=0; j<35; ++j) tx[j] = (uint8_t)(j*11);
    mcu_hal_spi_transfer_t x = {tx,rx,1,0x36};
    assert(lab_dma_open() && !lab_dma_open());
    assert(lab_dma_exchange(&x,0,10)==MCU_HAL_ERANGE);
    x.length = 36;
    assert(lab_dma_exchange(&x,0,10)==MCU_HAL_ERANGE);
    for (expected=2; expected<=35; ++expected) {
        timer = UINT32_MAX-1;
        x.length = expected;
        _SPI1RXIF = 1;
        assert(!lab_dma_exchange(&x,timer,10));
        assert(!DMA0CH && !DMA1CH);
        for (unsigned i=0; i<expected; ++i) assert(rx[i]==(tx[i]^0xcc));
    }
    expected = 35;
    x.tx = NULL;
    assert(!lab_dma_exchange(&x,timer,10));
    for (unsigned j=0; j<35; ++j) assert(rx[j]==(0x36^0xcc));
    x.rx = NULL;
    assert(!lab_dma_exchange(&x,timer,10));
    x.rx = rx;
    DMA1CHbits.CHEN = 1;
    assert(lab_dma_exchange(&x,timer,10)==MCU_HAL_ESTATE);
    DMA1CH = 0;
    for (fault=1; fault<=10; ++fault) {
        memset(rx,0x5a,sizeof(rx));
        timer = UINT32_MAX-2;
        mcu_hal_status_t want = fault==1 ? MCU_HAL_ESTATE :
            fault>=4 && fault<=6 ? MCU_HAL_ETIMEOUT : MCU_HAL_EIO;
        assert(lab_dma_exchange(&x,timer,8)==want);
        assert(!DMA0CH && !DMA1CH);
        for (unsigned j=0; j<35; ++j) assert(rx[j]==0x5a);
    }
    assert(lab_dma_exchange(&x,timer,10)==MCU_HAL_ESTATE);
}
