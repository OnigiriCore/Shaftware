/* SPI1 + CLKGEN9 + Timer1, optional dedicated DMA0/1. No FOC hardware backend, ADC, inverter or PWM pins.
 * 2 MHz fallback on reset FRC, fast SPI uses PLL1 or dedicated PLL2 in the timer experiment. */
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
volatile uint32_t ak_ssc_op_peak_raw, ak_ssc_op_over_125us, ak_ssc_op_over_62500ns;
#ifdef SHAFT_DIRECT
#if LAB_SPI_MHZ != 24
#error "Direct SPI timing profile needs 24 MHz"
#endif
static bool last_write;
/* Bit 8 marks nonstandard CSP feedforward. Bit 9 selects the AK DSP PI. */
#if defined(SHAFT_IRQ)
/* This experiment is never a regular fixture or a programming candidate. */
volatile const uint32_t ak_ssc_pdi_mode = 0x482u | (SHAFT_KHZ<<16)
#ifdef SHAFT_AK_PI
    | 0x200u
#endif
#ifdef SHAFT_TUNED_CSP
    | 0x100u
#endif
    ;
#elif defined(SHAFT_AK_PI)
volatile const uint32_t ak_ssc_pdi_mode = 0x382;
#elif defined(SHAFT_TUNED_CSP)
volatile const uint32_t ak_ssc_pdi_mode = 0x182;
#else
volatile const uint32_t ak_ssc_pdi_mode = 0x82;
#endif
#else
volatile const uint32_t ak_ssc_pdi_mode = 0x80;
#endif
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
#ifdef SHAFT_DMA
#include "ssc_lab_dma.h"
#define LAB_ENHANCED 0
#else
#define LAB_ENHANCED 1
#endif

/* DS80001162F issue 27, A1/A2. Do not use the peripheral bus as SPI host
 * clock. CLKGEN9 divides the selected source by 2 independently of FP. */
#ifdef SHAFT_IRQ
#define SPI_PARENT 6
#else
#define SPI_PARENT (LAB_SPI_MHZ == 2 ? 1 : 5)
#endif
static bool spi_clock_valid(void)
{
#ifdef SHAFT_IRQ
    if (!OSCCTRLbits.PLL2RDY || !PLL2CONbits.CLKRDY || PLL2CONbits.COSC!=1 ||
        PLL2DIVbits.PLLPRE!=1 || PLL2DIVbits.PLLFBDIV!=120 ||
        PLL2DIVbits.POSTDIV1!=5 || PLL2DIVbits.POSTDIV2!=1) return false;
#endif
    return CLK9CONbits.ON && CLK9CONbits.CLKRDY && !CLK9CONbits.OSWEN &&
        !CLK9CONbits.DIVSWEN && CLK9CONbits.COSC == SPI_PARENT &&
        CLK9DIVbits.INTDIV == 1 && CLK9DIVbits.FRACDIV == 0;
}

static mcu_hal_status_t start_spi_clock(void)
{
    uint32_t start = lab_raw();
    CLK9CONbits.ON = 1;
    CLK9CONbits.BOSC = 2;
    CLK9CONbits.FSCMEN = 1;
    CLK9DIVbits.INTDIV = 1;
    CLK9DIVbits.FRACDIV = 0;
    CLK9CONbits.DIVSWEN = 1;
    while (CLK9CONbits.DIVSWEN)
        if (lab_raw()-start >= 25000u) return MCU_HAL_ETIMEOUT;
    CLK9CONbits.NOSC = SPI_PARENT;
    CLK9CONbits.OSWEN = 1;
    while (!spi_clock_valid())
        if (lab_raw()-start >= 25000u) return MCU_HAL_ETIMEOUT;
    return MCU_HAL_OK;
}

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
#ifdef SHAFT_IRQ
    PLL2CONbits.ON = 1;
    PLL2CONbits.BOSC = 2;
    PLL2CONbits.FSCMEN = 1;
    PLL2DIVbits.PLLPRE = 1;
    PLL2DIVbits.PLLFBDIV = 120;
    PLL2DIVbits.POSTDIV1 = 5;
    PLL2DIVbits.POSTDIV2 = 1;
    PLL2CONbits.PLLSWEN = 1;
    WAIT_CLOCK(!PLL2CONbits.PLLSWEN);
    PLL2CONbits.FOUTSWEN = 1;
    WAIT_CLOCK(!PLL2CONbits.FOUTSWEN);
    PLL2CONbits.NOSC = 1;
    PLL2CONbits.OSWEN = 1;
    WAIT_CLOCK(!PLL2CONbits.OSWEN && OSCCTRLbits.PLL2RDY && PLL2CONbits.CLKRDY);
#endif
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
    mcu_hal_status_t spi_clock = start_spi_clock();
    if (spi_clock != MCU_HAL_OK) return spi_clock;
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
    if (!spi_clock_valid()) return MCU_HAL_ESTATE;
    SPI1CON1 = 0; SPI1CON2 = 0; SPI1IMSK = 0; SPI1STATbits.SPIROV = 0;
    RPCONbits.IOLOCK = 0;
    if (RPCONbits.IOLOCK) return MCU_HAL_ESTATE;
    lab_route();
    _SDI1R = LAB_MISO_RP; _SCK1R = LAB_SCK_RP;
    RPCONbits.IOLOCK = 1;
    if (!RPCONbits.IOLOCK || !lab_routed() ||
        _SDI1R != LAB_MISO_RP || _SCK1R != LAB_SCK_RP) return MCU_HAL_ESTATE;
    SPI1BRG = LAB_BRG;
    SPI1CON1bits.MSTEN = 1; SPI1CON1bits.ENHBUF = LAB_ENHANCED;
    SPI1CON1bits.MCLKEN = 1;
    SPI1CON1bits.CKE = 1;
    SPI1CON1bits.SMP = LAB_SPI_MHZ != 2;
    SPI1CON1bits.ON = 1;
    if (!SPI1CON1bits.ON || !SPI1CON1bits.MCLKEN || SPI1BRG != LAB_BRG ||
        SPI1CON1bits.ENHBUF != LAB_ENHANCED || SPI1CON1bits.SMP != (LAB_SPI_MHZ != 2)) {
        SPI1CON1bits.ON = 0;
        return MCU_HAL_ESTATE;
    }
#ifdef SHAFT_DMA
    if (!lab_dma_open()) {
        SPI1CON1bits.ON = 0;
        return MCU_HAL_ESTATE;
    }
#endif
    frame_timeout = cfg->timeout_ticks*LAB_RAW_PER_TICK;
    cs_high = lab_raw();
    opened = true;
    return MCU_HAL_OK;
}

void mcu_hal_spi_close(uint8_t bus)
{
    if (!bus && opened) {
        LAB_CS = 1;
        SPI1CON1bits.ON = 0;
#ifdef SHAFT_DMA
        DMA0CH = 0; DMA1CH = 0;
        DMACONbits.ON = 0;
#endif
        opened = false;
    }
}

mcu_hal_status_t mcu_hal_spi_transfer(uint8_t bus, const mcu_hal_spi_transfer_t *x)
{
    if (bus || !x || !x->length) return MCU_HAL_EINVAL;
    if (!opened) return MCU_HAL_ESTATE;
    uint32_t start = lab_raw();
    mcu_hal_status_t rc = MCU_HAL_ESTATE;
    if (!clock_valid() || !spi_clock_valid() || !SPI1CON1bits.MCLKEN ||
        SPI1CON1bits.ENHBUF != LAB_ENHANCED || !SPI1CON1bits.ON || SPI1BRG != LAB_BRG) goto done;
    if (!lab_empty() || lab_overrun() || lab_busy()) { rc = MCU_HAL_EIO; goto done; }
#if LAB_SPI_MHZ != 2
    /* LAN9253 SCS# inactive >= 50 ns. Two samples ensure at least
     * one full raw tick even at an arbitrary phase relative to Timer1. */
#ifdef SHAFT_DIRECT
    /* >=4 complete ticks after even a final BYTE write (250 ns). */
    while (lab_raw() - cs_high < (last_write ? 5u : 2u)) {
#else
    while (lab_raw() - cs_high < 2u) {
#endif
        if (!clock_valid()) goto done;
        if (lab_raw() - start >= frame_timeout) { rc = MCU_HAL_ETIMEOUT; goto done; }
    }
#endif
    LAB_CS = 0;
#ifdef SHAFT_DMA
#define TRANSFER_BYTES lab_dma_exchange
#else
#define TRANSFER_BYTES lab_exchange
#endif
#ifdef SHAFT_DIRECT
    last_write = x->tx && x->tx[0] == 2u;
    if (x->tx && x->tx[0] == 11u) {
        if (x->length < 6 || !x->rx) { rc = MCU_HAL_EINVAL; goto done; }
        mcu_hal_spi_transfer_t part = {x->tx, x->rx, 4, 0};
        rc = TRANSFER_BYTES(&part, start, frame_timeout);
        if (rc) goto done;
        /* Keep CS active. Even 5 whole T1 ticks + 7 SCK periods of
         * the mandatory dummy exceed 610 ns at FRC +2%. */
        uint32_t guard = lab_raw();
        while (lab_raw() - guard < 6u) {
            if (!clock_valid() || !spi_clock_valid()) { rc = MCU_HAL_ESTATE; goto done; }
            if (lab_raw()-start >= frame_timeout) { rc = MCU_HAL_ETIMEOUT; goto done; }
        }
        part.tx += 4; part.rx += 4; part.length = x->length-4;
        rc = TRANSFER_BYTES(&part, start, frame_timeout);
    } else
#endif
        rc = TRANSFER_BYTES(x, start, frame_timeout);
#undef TRANSFER_BYTES
    if (!rc && (!spi_clock_valid() || !SPI1CON1bits.ON)) rc = MCU_HAL_ESTATE;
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

#ifdef SHAFT_IRQ
/* Check the same fields in one snapshot per SFR on the hot IRQ path.
 * Keep the original foreground setup/timeout logic. */
static bool shaft_clocks_match(void)
{
    const uint32_t divmask = _PLL1DIV_PLLPRE_MASK | _PLL1DIV_PLLFBDIV_MASK |
        _PLL1DIV_POSTDIV1_MASK | _PLL1DIV_POSTDIV2_MASK;
    const uint32_t div = (1u<<24) | (120u<<8) | (5u<<3) | 1u;
    const uint32_t clk = _CLK1CON_CLKRDY_MASK | _CLK1CON_OSWEN_MASK |
        _CLK1CON_DIVSWEN_MASK | _CLK1CON_COSC_MASK;
    return (CLK1CON & clk) == (_CLK1CON_CLKRDY_MASK | 5u) &&
        !CLK1DIV &&
        (T1CON & (_T1CON_ON_MASK | _T1CON_TCS_MASK | _T1CON_TGATE_MASK |
                  _T1CON_TCKPS_MASK)) == (_T1CON_ON_MASK | (1u<<4)) &&
        PR1 == UINT32_MAX &&
        (OSCCTRL & (_OSCCTRL_PLL1RDY_MASK | _OSCCTRL_PLL2RDY_MASK)) ==
            (_OSCCTRL_PLL1RDY_MASK | _OSCCTRL_PLL2RDY_MASK) &&
        (PLL1CON & (_PLL1CON_COSC_MASK | _PLL1CON_CLKRDY_MASK | _PLL1CON_OSWEN_MASK |
                    _PLL1CON_PLLSWEN_MASK | _PLL1CON_FOUTSWEN_MASK)) ==
            (_PLL1CON_CLKRDY_MASK | 1u) &&
        (PLL1DIV & divmask) == div &&
        (PLL2CON & (_PLL2CON_CLKRDY_MASK | _PLL2CON_COSC_MASK)) ==
            (_PLL2CON_CLKRDY_MASK | 1u) &&
        (PLL2DIV & divmask) == div &&
        (CLK9CON & (clk | _CLK9CON_ON_MASK)) ==
            (_CLK9CON_ON_MASK | _CLK9CON_CLKRDY_MASK | SPI_PARENT) &&
        (CLK9DIV & (_CLK9DIV_INTDIV_MASK | _CLK9DIV_FRACDIV_MASK)) == (1u<<16);
}
#define SHAFT_CLOCKS_OK() shaft_clocks_match()
#include "ssc_lab_irq.h"
#endif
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
#ifdef SHAFT_IRQ
    if (!ak_ssc_status) shaft_start();
#endif
    while (!ak_ssc_status) {
#ifdef SHAFT_IRQ
        if (!shaft_alive()) {
            ak_ssc_status=MCU_HAL_ETIMEOUT;
            break;
        }
#endif
        uint32_t raw_begin = lab_raw(), begin = now();
        ak_ssc_stage = 5;
        ak_ssc_status = clock_valid() ? mcu_hal_ssc_service() : MCU_HAL_ESTATE;
        if (!ak_ssc_status) {
            uint32_t elapsed = mcu_hal_elapsed(now(),begin);
            if (elapsed > ak_ssc_peak_ticks) ak_ssc_peak_ticks = elapsed;
            ak_ssc_al_status = mcu_hal_ssc_al_state();
            if (ak_ssc_al_status == 8u) {
                uint32_t cycles = lab_raw()-raw_begin;
                if (cycles > ak_ssc_op_peak_raw) ak_ssc_op_peak_raw = cycles;
                if (4ull*cycles > 125u*LAB_RAW_PER_TICK) ++ak_ssc_op_over_62500ns;
                if (2ull*cycles > 125u*LAB_RAW_PER_TICK) ++ak_ssc_op_over_125us;
            }
            ++ak_ssc_loops;
        }
    }
#ifdef SHAFT_IRQ
    _CCT1IE=0;
    CCP1CON1bits.ON=0;
    shaft_tick(lab_raw(),true);
#endif
    mcu_hal_spi_close(0);
    T1CONbits.ON = 0;
    for (;;) { }
}
