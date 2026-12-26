/* Timer-only SCCP1. DS70005591D Tables 12-2, 26-2, vector 60.
 * No external pins. Mask only CCT1 during the foreground handoff. */
#ifndef SHAFT_CLOCKS_OK
#define SHAFT_CLOCKS_OK() (clock_valid() && spi_clock_valid())
#endif
#define IRQ_RAW (12000u/SHAFT_KHZ)
#define IRQ_PR (96000u/SHAFT_KHZ-1u)
extern void shaft_tick(uint32_t, bool);
static volatile uint32_t previous;
static uint32_t lock_start;
static bool restore_irq;
volatile uint32_t shaft_late_fp, shaft_max_gap_raw;
volatile uint32_t shaft_isrs, shaft_peak_raw, shaft_mask_raw, shaft_fault;

uint32_t shaft_raw(void) { return lab_raw(); }
void shaft_lock(void)
{
    restore_irq = _CCT1IE;
    _CCT1IE = 0;
    __asm__ volatile ("" ::: "memory");
    lock_start = lab_raw();
}
void shaft_unlock(void)
{
    uint32_t n = lab_raw()-lock_start;
    if (n>shaft_mask_raw) shaft_mask_raw=n;
    __asm__ volatile ("" ::: "memory");
    if (restore_irq && !shaft_fault) _CCT1IE=1;
}

#ifndef SHAFT_IRQ_MODEL
#define SHAFT_ISR __attribute__((interrupt,context,no_auto_psv))
#else
#define SHAFT_ISR
#endif
void SHAFT_ISR _CCT1Interrupt(void)
{
    _CCT1IF=0;
    uint32_t start=lab_raw(), gap=start-previous;
    uint32_t late=CCP1TMR;
    if (late>shaft_late_fp) shaft_late_fp=late;
    if (gap>shaft_max_gap_raw) shaft_max_gap_raw=gap;
    previous=start;
    ++shaft_isrs;
    if (!SHAFT_CLOCKS_OK() || CCP1PR!=IRQ_PR) shaft_fault=1;
    if (gap>=2u*IRQ_RAW || shaft_mask_raw>=IRQ_RAW) shaft_fault=2;
    if (!shaft_fault) shaft_tick(start,false);
    uint32_t elapsed=lab_raw()-start;
    if (elapsed>shaft_peak_raw) shaft_peak_raw=elapsed;
    if (_CCT1IF || elapsed>=IRQ_RAW) shaft_fault=3;
    if (shaft_fault) {
        _CCT1IE=0;
        shaft_tick(start,true);
    }
}
static void shaft_start(void)
{
    _CCT1IE=0;
    CCP1CON1=0; CCP1CON2=0; CCP1CON3=0;
    CCP1CON1bits.T32=1; /* CLKSEL=0, FP=96 MHz, prescale 1 */
    CCP1TMR=0; CCP1PR=IRQ_PR;
    _CCT1IP=6;
    _CCT1IF=0;
    previous=lab_raw();
    _CCT1IE=1;
    CCP1CON1bits.ON=1;
}

static bool shaft_alive(void)
{
    /* Load previous first. An interrupt between reads can only increase the
     * apparent gap by its duration. Retry when the timestamp changed. */
    uint32_t last=previous, raw=lab_raw();
    return !shaft_fault && _CCT1IE && CCP1CON1bits.ON &&
           (raw-last<2u*IRQ_RAW || last!=previous);
}
