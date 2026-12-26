/* Independent host reference for the virtual PI equations. */
#include "mcu_hal/foc.h"
#include <limits.h>
#include "shaft_gains.h"

static int32_t sat32(int64_t value)
{
    return value > INT32_MAX ? INT32_MAX : value < INT32_MIN ? INT32_MIN : (int32_t)value;
}
static int16_t limit16(int32_t value, int32_t lo, int32_t hi)
{
    return (int16_t)(value < lo ? lo : value > hi ? hi : value);
}
static int16_t rounded(int32_t v)
{
    return limit16((int32_t)(((int64_t)v + 32768) >> 16), INT16_MIN, INT16_MAX);
}

void shaft_axis_gains(mcu_hal_foc_t *s, unsigned index)
{
#ifdef SHAFT_TUNED_CSP
    _Static_assert(SHAFT_KHZ == 40 || SHAFT_KHZ == 100,"RL tuning interval");
    s->pi_d.kp_q15 = s->pi_q.kp_q15 = shaft_tuned_kp[index];
    s->pi_d.ki_q15 = s->pi_q.ki_q15 = (shaft_tuned_ki[index]*40 + SHAFT_KHZ/2)/SHAFT_KHZ;
#else
    s->pi_d.kp_q15 = s->pi_q.kp_q15 = shaft_KIP[index];
    s->pi_d.ki_q15 = s->pi_q.ki_q15 = (shaft_KII[index]*20 + SHAFT_KHZ/2)/SHAFT_KHZ;
#endif
    s->pi_d.out_limit_q15 = shaft_MCAF_CURRENT_CTRL_D_OUT_LIMIT[index];
    s->pi_q.out_limit_q15 = shaft_MCAF_CURRENT_CTRL_Q_OUT_LIMIT[index];
}

static int16_t model(mcu_hal_foc_pi_t *s, int16_t ref, int16_t actual, int16_t bus)
{
    int32_t err = limit16((int32_t)ref-actual, INT16_MIN, INT16_MAX);
    int16_t u = rounded(sat32(s->integral + 2LL*err*s->kp_q15));
    int32_t bound = (s->out_limit_q15*bus) >> 15;
    int16_t y = limit16(u,-bound,bound);
    int32_t delta = sat32(2LL*(err*s->ki_q15 - (int64_t)(u-y)*32767));
    s->integral = sat32((int64_t)s->integral+delta);
    return y;
}

void shaft_current(mcu_hal_foc_t *s, const mcu_hal_foc_input_t *in, int32_t *d, int32_t *q)
{
    /* Lab bus normalization only. 2048 represents the nominal simulated bus. */
    int16_t bus = limit16((int32_t)in->vbus_raw*16,0,32767);
    *d=model(&s->pi_d,in->id_ref_q15,s->id_meas_q15,bus);
    *q=model(&s->pi_q,in->iq_ref_q15,s->iq_meas_q15,bus);
}
