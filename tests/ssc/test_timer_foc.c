/* Compare the virtual transforms with the pinned, generic HAL. A half-gain
 * proportional controller makes this independent of vendor PI code or SSC. */
#include <assert.h>
#include "mcu_hal/foc.h"

#define SHAFT_IRQ 1
#define SHAFT_CURRENT_BACKEND 1
static struct { mcu_hal_foc_t foc; } axes[2];
static int32_t clip32(int32_t x, int32_t n) { return x < -n ? -n : x > n ? n : x; }
#include "shaft_foc.h"

void shaft_current(mcu_hal_foc_t *f, const mcu_hal_foc_input_t *in, int32_t *d, int32_t *q)
{
    assert(in->vbus_raw==2048 && in->id_ref_q15==0);
    *d = clip32((-f->id_meas_q15) >> 1,24000);
    *q = clip32((in->iq_ref_q15-f->iq_meas_q15) >> 1,24000);
}

int main(void)
{
    static const int16_t vectors[][3] = {
        {0,0,0}, {14000,14000,12000}, {-14000,-14000,-12000},
        {-14000,14000,12000}, {14000,-14000,-12000}, {105,-109,-17}
    };
    for (unsigned k=0; k<sizeof(vectors)/sizeof(vectors[0]); ++k) {
        mcu_hal_foc_t base, *test=&axes[k&1u].foc;
        assert(!mcu_hal_foc_init(&base,60400,80,16384,0));
        *test=base;
        for (unsigned angle=0; angle<65536; angle+=4) {
            mcu_hal_foc_input_t in={
                .ia_q15=vectors[k][0], .ib_q15=vectors[k][1], .iq_ref_q15=vectors[k][2],
                .vbus_raw=2048, .enable_outputs=true,
                .angle_step_u16=(uint16_t)(angle-base.elec_angle_u16)
            };
            assert(!mcu_hal_foc_step(&base,&in));
            assert(shaft_virtual_foc(k&1u,in.ia_q15,in.ib_q15,(uint16_t)angle,in.iq_ref_q15));
            assert(base.elec_angle_u16==test->elec_angle_u16 && test->outputs_enabled);
            assert(base.id_meas_q15==test->id_meas_q15 && base.iq_meas_q15==test->iq_meas_q15);
            assert(base.duty_u==test->duty_u && base.duty_v==test->duty_v && base.duty_w==test->duty_w);
        }
    }
    assert(!shaft_virtual_foc(0,14001,14000,0,0));
    assert(axes[0].foc.fault_mask==MCU_HAL_FOC_FAULT_OVERCURRENT);
    assert(!shaft_virtual_foc(0,0,0,0,0));
    axes[1].foc.pi_d.ki_q15=-1;
    assert(!shaft_virtual_foc(1,0,0,0,0));
    assert(axes[1].foc.fault_mask==MCU_HAL_FOC_FAULT_CONFIG);
}
