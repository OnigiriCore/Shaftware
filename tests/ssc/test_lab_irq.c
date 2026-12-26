/* Timer register model. Exercise the same interrupt entry as XC-DSC. */
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#define SHAFT_IRQ_MODEL
static uint32_t CCP1CON1, CCP1CON2, CCP1CON3, CCP1TMR, CCP1PR;
static struct { unsigned T32,ON; } CCP1CON1bits;
static unsigned _CCT1IP, _CCT1IF, _CCT1IE;
static uint32_t raw, work, calls, trips;
static bool good=true, pending;
static bool clock_valid(void) { return good; }
static bool spi_clock_valid(void) { return good; }
static uint32_t lab_raw(void) { return raw; }
#include "ssc_lab_irq.h"

void shaft_tick(uint32_t start, bool fault)
{
    if (fault) { ++trips; return; }
    assert(start==raw);
    ++calls;
    raw+=work;
    if (pending) _CCT1IF=1;
}
static void reset(void)
{
    shaft_mask_raw=shaft_fault=0;
    good=true;
    pending=false;
    work=0;
    raw=UINT32_MAX-10u;
    shaft_start();
    assert(shaft_alive() && _CCT1IP==6 && CCP1CON1bits.T32);
    assert(CCP1PR+1==IRQ_RAW*8);
}
int main(void)
{
    reset();
    shaft_lock();
    assert(!_CCT1IE);
    raw+=4;
    shaft_unlock();
    assert(_CCT1IE && shaft_mask_raw==4);
    for (unsigned i=0;i<100000;++i) {
        raw=previous+IRQ_RAW;
        work=i%(IRQ_RAW-1);
        _CCT1IF=1;
        _CCT1Interrupt();
        assert(shaft_alive() && !_CCT1IF && !trips);
    }
    assert(calls==100000);
    for (unsigned i=0;i<6;++i) {
        reset();
        raw+=IRQ_RAW;
        switch(i) {
        case 0: good=false; break;
        case 1: ++CCP1PR; break;
        case 2: raw+=IRQ_RAW; assert(!shaft_alive()); break;
        case 3: pending=true; break;
        case 4: work=IRQ_RAW; break;
        default: shaft_lock(); raw+=IRQ_RAW; shaft_unlock(); break;
        }
        _CCT1Interrupt();
        assert(shaft_fault && trips==i+1 && !_CCT1IE && !shaft_alive());
        shaft_lock(); shaft_unlock();
        assert(!_CCT1IE);
    }
}
