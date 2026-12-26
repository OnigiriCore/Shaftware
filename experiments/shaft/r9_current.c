/* Offline AK-only PI adapter. sat_PI.c is compiled separately, without edits.
 * No MC106 board initialization. One signed-Q15 state per axis and component. */
#include "mcu_hal/foc.h"
#include "shaft_gains.h"
#include "sat_PI.h"
#include <limits.h>
#if !defined(SHAFT_IRQ) || !defined(__dsPIC33AK512MPS512__) || !defined(SHAFT_TUNED_CSP) || (SHAFT_KHZ != 40 && SHAFT_KHZ != 100)
#error "Expected tuned MPS512 virtual axes at 40 or 100 kHz"
#endif

/* Immutable tuning and a fixed 2048 virtual bus. Only the timer ISR uses
 * these workspaces. The canonical integrals remain in the HAL so a stop
 * immediately invalidates any integrator scratch left by a previous call. */
static MCAF_PISTATE_T pair[2][2];

static void tune(MCAF_PISTATE_T *pi, const mcu_hal_foc_pi_t *s)
{
    int16_t limit = (int16_t)((s->out_limit_q15 * INT16_MAX) >> 15);
    pi->kp = (int16_t)s->kp_q15;
    pi->ki = (int16_t)s->ki_q15;
    pi->kc = INT16_MAX;
    pi->outMax = limit;
    pi->outMin = -limit;
}

void shaft_pair_current(unsigned i, mcu_hal_foc_t *s, int16_t ref, int32_t *d, int32_t *q)
{
    MCAF_PISTATE_T *p = pair[i];
    int16_t vd, vq;
    p[0].integrator = s->pi_d.integral;
    p[1].integrator = s->pi_q.integral;
    MCAF_ControllerPIUpdate(0,s->id_meas_q15,&p[0],MCAF_SAT_NONE,&vd,0);
    MCAF_ControllerPIUpdate(ref,s->iq_meas_q15,&p[1],MCAF_SAT_NONE,&vq,0);
    s->pi_d.integral = p[0].integrator;
    s->pi_q.integral = p[1].integrator;
    *d = vd;
    *q = vq;
}

void shaft_axis_gains(mcu_hal_foc_t *s, unsigned i)
{
    s->pi_d.kp_q15 = s->pi_q.kp_q15 = shaft_tuned_kp[i];
    s->pi_d.ki_q15 = s->pi_q.ki_q15 = (shaft_tuned_ki[i]*40 + SHAFT_KHZ/2)/SHAFT_KHZ;
    s->pi_d.out_limit_q15 = shaft_MCAF_CURRENT_CTRL_D_OUT_LIMIT[i];
    s->pi_q.out_limit_q15 = shaft_MCAF_CURRENT_CTRL_Q_OUT_LIMIT[i];
    tune(&pair[i][0], &s->pi_d);
    tune(&pair[i][1], &s->pi_q);
}
