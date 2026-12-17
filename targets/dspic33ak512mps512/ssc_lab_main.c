/* SPI1 + Timer1 only. No FOC hardware backend, ADC, inverter or PWM pins.
 * 2 MHz fallback on reset FRC, higher SCK profiles use PLL1. */
#include <xc.h>
#include "mcu_hal/ssc_port.h"
#include "mcu_hal/spi.h"
#include "ssc_lab_pins.h"

#if !defined(MCU_HAL_SSC_COMM_BRINGUP) || !defined(MCU_HAL_VIRTUAL_AXES)
#error "Lab profile needs communication and virtual axes"
#endif
#if VENDOR_ID == 0 || PRODUCT_CODE == 0 || REVISION_NUMBER == 0
#error "Missing identity"
#endif

volatile mcu_hal_status_t ak_ssc_status = MCU_HAL_ESTATE;
volatile uint16_t ak_ssc_al_status, ak_ssc_stage;
volatile uint32_t ak_ssc_loops, ak_ssc_peak_ticks, ak_ssc_spi_ok;
volatile uint32_t ak_ssc_spi_bytes, ak_ssc_spi_raw_ticks;
volatile uint32_t ak_ssc_probe_ok, ak_ssc_probe_raw_ticks;
volatile const uint32_t ak_ssc_spi_mhz = LAB_SPI_MHZ;
static mcu_hal_lan9253_t esc;
static uint32_t frame_timeout, cs_high;
static bool opened;
static inline uint32_t lab_raw(void) { return TMR1; }
static inline bool lab_overrun(void) { return SPI1STATbits.SPIROV; }
static inline bool lab_full(void) { return SPI1STATbits.SPITBF; }
static inline bool lab_empty(void) { return SPI1STATbits.SPIRBE; }
static inline bool lab_busy(void) { return SPI1STATbits.SPIBUSY; }
static inline void lab_write(uint8_t b) { SPI1BUF = b; }
static inline uint8_t lab_read(void) { return (uint8_t)SPI1BUF; }
static bool clock_valid(void);
#include "ssc_lab_io.h"

static bool timer_valid(void)
{
    return CLK1CONbits.CLKRDY && !CLK1CONbits.OSWEN && !CLK1CONbits.DIVSWEN &&
           !CLK1DIV && T1CONbits.ON && !T1CONbits.TCS && !T1CONbits.TGATE &&
           T1CONbits.TCKPS == 1 && PR1 == UINT32_MAX;
}

static bool clock_valid(void)
{
#if LAB_SPI_MHZ == 2
    return CLK1CONbits.COSC == 1 && timer_valid();
#else
    return CLK1CONbits.COSC == 5 && timer_valid() && OSCCTRLbits.PLL1RDY &&
           PLL1CONbits.COSC == 1 && PLL1CONbits.CLKRDY && !PLL1CONbits.OSWEN &&
           !PLL1CONbits.PLLSWEN && !PLL1CONbits.FOUTSWEN &&
           PLL1DIVbits.PLLPRE == 1 && PLL1DIVbits.PLLFBDIV == 120 &&
           PLL1DIVbits.POSTDIV1 == 5 && PLL1DIVbits.POSTDIV2 == 1;
#endif
}

#if LAB_SPI_MHZ != 2
/* FRC 8 MHz -> VCO 960 MHz -> CPU 192 MHz, FP 96 MHz. Start on
 * reset FRC. One Timer1 budget (50 ms at reset, tighter after switch).
 * A failed switch never enables SPI or binds an incorrectly scaled clock. */
static mcu_hal_status_t start_pll(void)
{
    uint32_t start = lab_raw();
#define WAIT_CLOCK(condition) do { \
    while (!(condition)) { \
        if (lab_raw() - start >= 25000u) return MCU_HAL_ETIMEOUT; \
    } \
} while (0)
    PLL1CONbits.ON = 1;
    PLL1CONbits.BOSC = 2;
    PLL1CONbits.FSCMEN = 1;
    PLL1DIVbits.PLLPRE = 1;
    PLL1DIVbits.PLLFBDIV = 120;
    PLL1DIVbits.POSTDIV1 = 5;
    PLL1DIVbits.POSTDIV2 = 1;
    PLL1CONbits.PLLSWEN = 1;
    WAIT_CLOCK(!PLL1CONbits.PLLSWEN);
    PLL1CONbits.FOUTSWEN = 1;
    WAIT_CLOCK(!PLL1CONbits.FOUTSWEN);
    PLL1CONbits.NOSC = 1;
    PLL1CONbits.OSWEN = 1;
    WAIT_CLOCK(!PLL1CONbits.OSWEN && OSCCTRLbits.PLL1RDY && PLL1CONbits.CLKRDY);
    CLK1CONbits.NOSC = 5;
    CLK1CONbits.OSWEN = 1;
    WAIT_CLOCK(!CLK1CONbits.OSWEN && CLK1CONbits.CLKRDY);
#undef WAIT_CLOCK
    return MCU_HAL_OK;
}
#endif

static mcu_hal_status_t timer_start(void)
{
    const mcu_hal_time_source_t ts = {now, 2};
    _T1IE = 0;
    T1CON = 0; TMR1 = 0; PR1 = UINT32_MAX;
    T1CONbits.TCKPS = 1; T1CONbits.ON = 1;
    if (CLK1CONbits.COSC != 1 || !timer_valid()) return MCU_HAL_ESTATE;
#if LAB_SPI_MHZ != 2
    mcu_hal_status_t rc = start_pll();
    if (rc) return rc;
#endif
    if (!clock_valid()) return MCU_HAL_ESTATE;
    raw_epoch = lab_raw();
    return mcu_hal_time_bind(&ts);
}

mcu_hal_status_t mcu_hal_spi_open(uint8_t bus, const mcu_hal_spi_config_t *cfg)
{
    if (bus || !cfg || !mcu_hal_timeout_is_valid(cfg->timeout_ticks)) return MCU_HAL_EINVAL;
    if (opened) return MCU_HAL_EBUSY;
    if (cfg->timeout_ticks > MCU_HAL_TIME_MAX_TIMEOUT_TICKS/LAB_RAW_PER_TICK)
        return MCU_HAL_ERANGE;
    if (cfg->mode != MCU_HAL_SPI_MODE0 || cfg->cs_owner != MCU_HAL_SPI_CS_SOFTWARE ||
        cfg->bit_order != MCU_HAL_SPI_MSB_FIRST || cfg->frequency_hz != LAB_SPI_MHZ*1000000u ||
        cfg->chip_select != LAB_CS_RP) return MCU_HAL_ENOTSUP;
    if (!clock_valid()) return MCU_HAL_ESTATE;
    SPI1CON1 = 0; SPI1CON2 = 0; SPI1IMSK = 0; SPI1STATbits.SPIROV = 0;
    RPCONbits.IOLOCK = 0;
    if (RPCONbits.IOLOCK) return MCU_HAL_ESTATE;
    lab_route();
    _SDI1R = LAB_MISO_RP; _SCK1R = LAB_SCK_RP;
    RPCONbits.IOLOCK = 1;
    if (!RPCONbits.IOLOCK || !lab_routed() ||
        _SDI1R != LAB_MISO_RP || _SCK1R != LAB_SCK_RP) return MCU_HAL_ESTATE;
    SPI1BRG = LAB_BRG;
    SPI1CON1bits.MSTEN = 1; SPI1CON1bits.ENHBUF = 1;
    SPI1CON1bits.CKE = 1;
    SPI1CON1bits.SMP = LAB_SPI_MHZ != 2;
    SPI1CON1bits.ON = 1;
    if (!SPI1CON1bits.ON || SPI1CON1bits.MCLKEN || SPI1BRG != LAB_BRG ||
        !SPI1CON1bits.ENHBUF || SPI1CON1bits.SMP != (LAB_SPI_MHZ != 2)) {
        SPI1CON1bits.ON = 0;
        return MCU_HAL_ESTATE;
    }
    frame_timeout = cfg->timeout_ticks*LAB_RAW_PER_TICK;
    cs_high = lab_raw();
    opened = true;
    return MCU_HAL_OK;
}

void mcu_hal_spi_close(uint8_t bus)
{
    if (!bus && opened) { LAB_CS = 1; SPI1CON1bits.ON = 0; opened = false; }
}

mcu_hal_status_t mcu_hal_spi_transfer(uint8_t bus, const mcu_hal_spi_transfer_t *x)
{
    if (bus || !x || !x->length) return MCU_HAL_EINVAL;
    if (!opened) return MCU_HAL_ESTATE;
    uint32_t start = lab_raw();
    mcu_hal_status_t rc = MCU_HAL_ESTATE;
    if (!clock_valid() || !SPI1CON1bits.ON || SPI1BRG != LAB_BRG) goto done;
    if (!lab_empty() || lab_overrun() || lab_busy()) { rc = MCU_HAL_EIO; goto done; }
#if LAB_SPI_MHZ != 2
    /* LAN9253 SCS# inactive >= 50 ns. Two samples ensure at least
     * one full raw tick even at an arbitrary phase relative to Timer1. */
    while (lab_raw() - cs_high < 2u) {
        if (!clock_valid()) goto done;
        if (lab_raw() - start >= frame_timeout) { rc = MCU_HAL_ETIMEOUT; goto done; }
    }
#endif
    LAB_CS = 0;
    rc = lab_exchange(x, start, frame_timeout);
done:
    LAB_CS = 1;
    cs_high = lab_raw();
    if (rc) mcu_hal_spi_close(bus);
    else {
        ++ak_ssc_spi_ok;
        ak_ssc_spi_bytes += x->length;
        ak_ssc_spi_raw_ticks += cs_high - start;
    }
    return rc;
}

int main(void)
{
    const mcu_hal_spi_config_t spi = {LAB_SPI_MHZ*1000000u, MCU_HAL_SPI_MODE0, MCU_HAL_SPI_MSB_FIRST,
                                    MCU_HAL_SPI_CS_SOFTWARE, LAB_CS_RP, 1000};
    ak_ssc_stage = 1; ak_ssc_status = timer_start();
    if (!ak_ssc_status) { ak_ssc_stage = 2; ak_ssc_status = mcu_hal_spi_open(0, &spi); }
    if (!ak_ssc_status) {
        ak_ssc_stage = 3;
        esc.spi_bus = 0;
        ak_ssc_status = lab_probe(&esc, &ak_ssc_probe_ok, &ak_ssc_probe_raw_ticks);
        if (!ak_ssc_status) ak_ssc_status = mcu_hal_lan9253_pdi_open(&esc, 0, 500000);
        esc.csr_timeout_ticks = 25000;
    }
    if (!ak_ssc_status) { ak_ssc_stage = 4; ak_ssc_status = mcu_hal_ssc_start(&esc, 50000); }
    while (!ak_ssc_status) {
        uint32_t begin = now();
        ak_ssc_stage = 5;
        ak_ssc_status = clock_valid() ? mcu_hal_ssc_service() : MCU_HAL_ESTATE;
        if (!ak_ssc_status) {
            uint32_t elapsed = mcu_hal_elapsed(now(),begin);
            if (elapsed > ak_ssc_peak_ticks) ak_ssc_peak_ticks = elapsed;
            ak_ssc_al_status = mcu_hal_ssc_al_state();
            ++ak_ssc_loops;
        }
    }
    mcu_hal_spi_close(0);
    T1CONbits.ON = 0;
    for (;;) { }
}
