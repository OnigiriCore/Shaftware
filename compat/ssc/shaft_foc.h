/* Private to the two fixed virtual loads in virtual_axes.c. The measured
 * phases come from the clipped plant and angle = position * 4 modulo 65536.
 * No ADC, programmable bus, user gains, or physical switching outputs. */
#if !defined(SHAFT_IRQ) || !defined(SHAFT_CURRENT_BACKEND)
#error "shaft_foc needs virtual timer axes and the external current adapter"
#endif
_Static_assert(MCU_HAL_FOC_PWM_MIN_DUTY_TICKS == 120 && (-3 >> 1) == -2,
               "virtual PWM scale and arithmetic signed shift");
static const int16_t lab_wave[4097] = {
#include "shaft_wave.inc"
};

#ifdef SHAFT_AK_PI
extern void shaft_pair_current(unsigned, mcu_hal_foc_t *, int16_t, int32_t *, int32_t *);
#else
extern void shaft_current(mcu_hal_foc_t *, const mcu_hal_foc_input_t *, int32_t *, int32_t *);
#endif

static inline __attribute__((always_inline)) bool shaft_virtual_foc(
        unsigned i, int32_t ia, int32_t ib, uint16_t angle, int16_t ref)
{
    mcu_hal_foc_t *f = &axes[i].foc;
    if (f->fault_mask) return false;
    if (f->pwm_period_ticks != 60400 || f->deadtime_ticks != 80 ||
        f->max_current_q15 != 28000 ||
        (uint32_t)(f->pi_d.kp_q15 | f->pi_q.kp_q15 |
                   f->pi_d.ki_q15 | f->pi_q.ki_q15) > 32767u ||
        (uint32_t)f->pi_d.out_limit_q15 - 1u >= 32767u ||
        (uint32_t)f->pi_q.out_limit_q15 - 1u >= 32767u) {
        f->fault_mask |= MCU_HAL_FOC_FAULT_CONFIG;
        return false;
    }
    /* These bounds also enforce |ic| = |ia+ib| <= 28000. */
    if ((uint32_t)ia+14000u > 28000u || (uint32_t)ib+14000u > 28000u) {
        f->fault_mask |= MCU_HAL_FOC_FAULT_OVERCURRENT;
        return false;
    }
    f->elec_angle_u16 = angle;
    unsigned k = (angle & 16383u) >> 2;
    if (angle & 16384u) k = 4096u-k;
    int32_t s = lab_wave[k], c = lab_wave[4096u-k];
    if (angle & 32768u) s = -s;
    if ((angle ^ (angle << 1)) & 32768u) c = -c;

    int32_t beta = ((ia+2*ib)*18919) >> 15;
    int32_t id = (ia*c+beta*s) >> 15;
    int32_t iq = (beta*c-ia*s) >> 15;
    f->id_meas_q15 = (int16_t)clip32(id,32767);
    f->iq_meas_q15 = (int16_t)clip32(iq,32767);
    int32_t vd, vq;
#ifdef SHAFT_AK_PI
    shaft_pair_current(i,f,ref,&vd,&vq);
#else
    const mcu_hal_foc_input_t sample = { .iq_ref_q15=ref, .vbus_raw=2048 };
    shaft_current(f,&sample,&vd,&vq);
#endif
    int32_t u = (vd*c-vq*s) >> 15;
    int32_t root3 = (((vd*s+vq*c) >> 15)*28378) >> 14;
    int32_t v = (-u+root3) >> 1, w = (-u-root3) >> 1;
    int32_t lo = u < v ? u : v, hi = u > v ? u : v;
    int32_t off = ((lo < w ? lo : w)+(hi > w ? hi : w)) >> 1;
    f->duty_u = (uint32_t)(30200 + ((clip32(u-off,32767)*30080) >> 15));
    f->duty_v = (uint32_t)(30200 + ((clip32(v-off,32767)*30080) >> 15));
    f->duty_w = (uint32_t)(30200 + ((clip32(w-off,32767)*30080) >> 15));
    f->outputs_enabled = true;
    return true;
}
