/* Fixed two-axis lab profile. External SSC owns ESM, FSA and CoE.
 * No output hardware is linked. Default is one numerical step per consumed SM2 update. */
#include "mcu_hal/foc.h"
#ifdef SHAFT_COMPUTE_ONLY
#if !defined(SHAFT_RL40) || defined(SHAFT_TEST_OBJECTS) || defined(MCU_HAL_SSC_COMM_BRINGUP)
#error "Compute probe requires RL40 and excludes the communications layer"
#endif
typedef struct {
    int32_t objPositionActualValue, objVelocityActualValue;
    int16_t objTorqueActualValue;
    uint16_t objErrorCode;
} axis_feedback_t;
#else
#ifdef SHAFT_TEST_OBJECTS
#include "test_objects.h"
#else
#include "ecatslv.h"
#include "ecatappl.h"
#include "applInterface.h"
#include "cia402appl.h"
#include "coeappl.h"
#endif
typedef CiA402Objects axis_feedback_t;
#endif
#ifdef SHAFT_RL40
#if !defined(SHAFT_IRQ) || !defined(SHAFT_MULTIRATE) || SHAFT_KHZ != 40 || defined(SHAFT_CURRENT_BACKEND)
#error "Identified gains require the native 40 kHz timer"
#endif
#include "shaft_rl.h"
#endif
#include <limits.h>

#ifndef SHAFT_COMPUTE_ONLY
static bool fresh;
extern TCiA402Axis LocalAxes[MAX_AXES];
extern UINT16 sample_GenerateMapping(UINT16 *, UINT16 *);
extern void sample_Application(void);
_Static_assert(MAX_AXES == 2 && MAX_PD_INPUT_SIZE == 26 && MAX_PD_OUTPUT_SIZE == 26,
               "fixed profile requires two 13-byte PDOs per direction");
#endif

typedef struct {
    mcu_hal_foc_t foc;
    int32_t ia, ib, speed, fraction, trim, residual;
    int16_t target;
    int8_t mode;
} lab_axis;
static lab_axis axes[2];
#ifdef SHAFT_RL40
static void set_rl40_gains(unsigned i)
{
    axes[i].foc.pi_d.kp_q15 = shaft_rl[i][0];
    axes[i].foc.pi_q.kp_q15 = shaft_rl[i][1];
    axes[i].foc.pi_d.ki_q15 = axes[i].foc.pi_q.ki_q15 = shaft_rl[i][2];
}
#endif
#ifdef SHAFT_MULTIRATE
/* Default virtual grid or optional timer interrupt. No physical PWM. */
#ifdef SHAFT_IRQ
/* CCT1 never writes motion state while disarmed. Foreground changes the
 * gate only with CCT1 masked. The lock helpers include compiler barriers. */
static volatile bool armed, expired;
#ifndef SHAFT_COMPUTE_ONLY
static uint32_t received;
extern void shaft_lock(void);
extern void shaft_unlock(void);
extern uint32_t shaft_raw(void);
#endif
static uint32_t stamp, lifetime;
static axis_feedback_t shadow[2];
#define FEEDBACK(i) shadow[i]
#else
static bool armed, expired;
#define FEEDBACK(i) LocalAxes[i].Objects
static uint32_t last, stamp, current;
static uint32_t substep;
#endif
static unsigned phase;
#ifndef SHAFT_KHZ
#define SHAFT_KHZ 20
#endif
_Static_assert(SHAFT_KHZ == 20 || SHAFT_KHZ == 40 || SHAFT_KHZ == 100, "virtual rate");
#ifdef SHAFT_IRQ
#define SPEED_DIV (SHAFT_KHZ/10)
#define POS_DIV (SHAFT_KHZ/4)
#else
#define SPEED_DIV (SHAFT_KHZ/4)
#define POS_DIV (SHAFT_KHZ/2)
#endif
/* Hold the last consumed pair across asynchronous SM2/Sync0 events. */
static int32_t pos_cmd[2], vel_cmd[2], iq_cmd[2];
#ifdef SHAFT_HOST_AB
bool lab_bypass;
#endif
static int32_t velocity[2], torque[2], correction[2];
uint32_t lab_steps[3];
#define POS_SCALE (64000*SHAFT_KHZ)
#else
#define FEEDBACK(i) LocalAxes[i].Objects
#define POS_SCALE 64000
#endif
#ifndef SHAFT_COMPUTE_ONLY
static const TSDOINFOENTRYDESC torque_desc = {
    DEFTYPE_INTEGER16, 16, ACCESS_READWRITE | OBJACCESS_RXPDOMAPPING
};
static const UCHAR target_name[] = "Target torque\0\377";
static TOBJECT torque_od[2];
#endif

static inline int32_t limited(int64_t x, int32_t limit)
{
    return x < -limit ? -limit : (x > limit ? limit : (int32_t)x);
}

static inline int32_t clip32(int32_t x, int32_t lim)
{
    return x < -lim ? -lim : x > lim ? lim : x;
}

#ifdef SHAFT_WAVE4
#include "shaft_foc.h"
#endif

static void stop(unsigned i)
{
    lab_axis *v = &axes[i];
    axis_feedback_t *o = &FEEDBACK(i);
    v->ia = v->ib = v->speed = v->fraction = v->trim = v->residual = 0;
    o->objVelocityActualValue = o->objTorqueActualValue = 0;
    mcu_hal_foc_safe_stop(&v->foc, 0);
}

#ifndef SHAFT_COMPUTE_ONLY
/* DC may stop calling APPL_Application altogether when Sync0 is lost. */
void lab_axes_idle(void)
{
#ifdef SHAFT_IRQ
    shaft_lock();
#endif
#ifdef SHAFT_MULTIRATE
    armed = false;
    expired = true;
#endif
#ifdef SHAFT_IRQ
    shaft_unlock();
#endif
    fresh = false;
    for (unsigned i = 0; i < 2; ++i) {
        CiA402Objects *o = &LocalAxes[i].Objects;
        stop(i);
        axes[i].mode = 0;
        axes[i].target = 0;
#ifdef SHAFT_IRQ
        o->objVelocityActualValue = o->objTorqueActualValue = 0;
#endif
        o->objControlWord = 0;
        o->objModesOfOperationDisplay = 0;
        o->objStatusWord &= (uint16_t)~STATUSWORD_DRIVE_FOLLOWS_COMMAND;
    }
}

UINT16 APPL_GenerateMapping(UINT16 *in, UINT16 *out)
{
    if (sRxPDOassign.u16SubIndex0 != 2 || sTxPDOassign.u16SubIndex0 != 2 ||
        sConfiguredModuleIdentList.u16SubIndex0 != 2)
        return ALSTATUSCODE_NOVALIDOUTPUTS;
    for (unsigned i = 0; i < 2; ++i) {
        if (sRxPDOassign.aEntries[i] != 0x1600 + 16*i ||
            sTxPDOassign.aEntries[i] != 0x1a00 + 16*i ||
            sConfiguredModuleIdentList.aEntries[i] != CSV_CSP_MODULE_ID)
            return ALSTATUSCODE_NOVALIDOUTPUTS;
    }
    UINT16 rc = sample_GenerateMapping(in, out);
    if (rc) return rc;
    if (*in != 26 || *out != 26) return ALSTATUSCODE_NOVALIDOUTPUTS;
    for (unsigned i = 0; i < 2; ++i)
        LocalAxes[i].Objects.objSupportedDriveModes = 0x380u;
    return 0;
}

UINT16 lab_axes_init(void)
{
    sConfiguredModuleIdentList.u16SubIndex0 = sDetectedModuleIdentList.u16SubIndex0 = 2;
    sRxPDOassign.u16SubIndex0 = sTxPDOassign.u16SubIndex0 = sModuleProfileInfo.u16SubIndex0 = 2;
    for (unsigned i = 0; i < 2; ++i) {
        CiA402Objects *o = &LocalAxes[i].Objects;
        uint32_t offset = i * 0x08000000u;
        sConfiguredModuleIdentList.aEntries[i] = sDetectedModuleIdentList.aEntries[i] = CSV_CSP_MODULE_ID;
        sRxPDOassign.aEntries[i] = 0x1600 + 16*i;
        sTxPDOassign.aEntries[i] = 0x1a00 + 16*i;
        sModuleProfileInfo.aEntries[i] = 2;
        o->sRxPDOMap0.aEntries[3] = offset + 0x60710010u;
        o->sRxPDOMap0.aEntries[4] = offset + 0x60600008u;
        o->sTxPDOMap0.aEntries[3] = offset + 0x60770010u;
        o->sTxPDOMap0.aEntries[4] = offset + 0x60610008u;
        o->objQuickStopOptionCode = 0;
        torque_od[i] = (TOBJECT){
            .Index = (UINT16)(0x6071 + 0x800*i),
            .ObjDesc = {DEFTYPE_INTEGER16, OBJCODE_VAR << 8},
            .pEntryDesc = &torque_desc, .pName = target_name,
            .pVarPtr = &axes[i].target
        };
        /* Virtual PWM only. Keep (period/2 - 120)*plant_gain = 30080
         * while replacing 16 current units per duty tick by one. */
        if (COE_AddObjectToDic(&torque_od[i]) ||
            mcu_hal_foc_init(&axes[i].foc, 60400, 80, 98304, 32768) != MCU_HAL_OK)
            return 1;
#ifdef SHAFT_RL40
        set_rl40_gains(i);
#elif defined(SHAFT_CURRENT_BACKEND)
        extern void shaft_axis_gains(mcu_hal_foc_t *, unsigned);
        shaft_axis_gains(&axes[i].foc,i);
#endif
    }
#ifdef MCU_HAL_LAB_SYNC0
    sSyncManInPar.u16SyncTypesSupported = sSyncManOutPar.u16SyncTypesSupported =
        SYNCTYPE_FREERUNSUPP | SYNCTYPE_DCSYNC0SUPP;
#endif
    return APPL_GenerateMapping(&nPdInputSize, &nPdOutputSize);
}

/* Explicit little-endian packing also covers the odd address of axis two. */
static uint32_t get(const uint8_t *p, unsigned n)
{
    uint32_t a = 0;
    while (n) a = (a << 8) | p[--n];
    return a;
}
static void put(uint8_t *p, uint32_t a, unsigned n)
{
    while (n--) { *p++ = (uint8_t)a; a >>= 8; }
}
void APPL_OutputMapping(UINT16 *data)
{
    const uint8_t *p = (const uint8_t *)data;
    for (unsigned i = 0; i < 2; ++i, p += 13) {
        CiA402Objects *o = &LocalAxes[i].Objects;
        o->objControlWord = (uint16_t)get(p, 2);
        o->objTargetPosition = (int32_t)get(p+2, 4);
        o->objTargetVelocity = (int32_t)get(p+6, 4);
        axes[i].target = (int16_t)get(p+10, 2);
        o->objModesOfOperation = (int8_t)p[12];
    }
#ifdef SHAFT_IRQ
    received = shaft_raw();
#endif
    fresh = true;
}

void APPL_InputMapping(UINT16 *data)
{
    uint8_t *p = (uint8_t *)data;
    for (unsigned i = 0; i < 2; ++i, p += 13) {
        const CiA402Objects *o = &LocalAxes[i].Objects;
        put(p, o->objStatusWord, 2);
        put(p+2, (uint32_t)o->objPositionActualValue, 4);
        put(p+6, (uint32_t)o->objVelocityActualValue, 4);
        put(p+10, (uint16_t)o->objTorqueActualValue, 2);
        p[12] = (uint8_t)o->objModesOfOperationDisplay;
    }
}

#endif

/* Ties toward positive infinity give a unique residual in [-d/2, d/2).
 * Rounding both ties away from zero can toggle a stationary position. */
static inline int32_t round_div(int32_t n, int32_t d)
{
#if defined(SHAFT_IRQ) && defined(__XC_DSC__)
    if (d==64) return (n+32)>>6;
    if (d==1024) return (n+512)>>10;
#endif
    return (n + (n < 0 ? 1 - d/2 : d/2))/d;
}

/* Synthetic wye RL load, normalized torque and viscous inertia. Virtual dt
 * is 1 ms by default, 1/SHAFT_KHZ ms in multirate (discrete gains retained). The actual C current loop sees phase measurements from prior PWM.
 * Position units are counts, one electrical turn is 16384 counts. */
#ifdef SHAFT_IRQ
/* Specialize the two constant axis offsets while keeping one source. */
static inline __attribute__((always_inline)) void advance(unsigned i, bool position_due, bool speed_due)
#else
static void advance(unsigned i)
#endif
{
    lab_axis *v = &axes[i];
    axis_feedback_t *o = &FEEDBACK(i);
#ifdef SHAFT_MULTIRATE
#ifdef SHAFT_IRQ
    if (position_due) {
#else
    if (phase % POS_DIV == 0) {
#endif
    int32_t demand = clip32(vel_cmd[i], 20000);
    int32_t position = pos_cmd[i];
#else
    int32_t demand = limited(o->objTargetVelocity, 20000);
    int32_t position = o->objTargetPosition;
#endif
    if (v->mode == 8) {
#if defined(SHAFT_IRQ)
        /* Magnitude subtraction in uint32 covers both signed endpoints.
         * At >=301 counts the half-count residual cannot undo saturation. */
        int32_t actual = o->objPositionActualValue;
        bool forward = position >= actual;
        uint32_t distance = forward ? (uint32_t)position-(uint32_t)actual :
                                      (uint32_t)actual-(uint32_t)position;
        if (distance > 300u) demand = forward ? 20000 : -20000;
        else {
            int32_t span = (int32_t)distance * POS_SCALE;
            int32_t dx = (forward ? span : -span) - v->fraction;
            demand = clip32(dx,300*POS_SCALE)/(15*(POS_SCALE/1000));
        }
#else
        int64_t dx = ((int64_t)position - o->objPositionActualValue)*POS_SCALE - v->fraction;
        /* 15 ms position error time constant. Limit before narrowing. */
        demand = limited(dx, 300*POS_SCALE)/(15*(POS_SCALE/1000));
#endif
#ifdef SHAFT_MULTIRATE
#ifdef SHAFT_TUNED_CSP
        /* Explicit lab convention. Only a paired CSP frame supplies feedforward.
         * Each 0x60FF is signed counts/s for the corresponding 0x607A. */
        if (axes[0].mode == 8 && axes[1].mode == 8)
            demand += clip32(vel_cmd[i], 20000);
#endif
        demand = clip32(demand + correction[i], 20000);
#endif
    }
#ifdef SHAFT_MULTIRATE
    velocity[i] = demand;
    }
#ifdef SHAFT_IRQ
    if (speed_due) {
#else
    if (phase % SPEED_DIV == 0) {
#endif
    int32_t demand = velocity[i];
#endif
    int32_t iq;
    if (v->mode == 10) {
#ifdef SHAFT_MULTIRATE
        iq = clip32(iq_cmd[i], 1000)*12;
#else
        iq = limited(v->target, 1000)*12;
#endif
    } else {
        /* Known drag needs iq = speed/4. PI correction in Q10, with
         * integral separation outside the trim band and at saturation.
         * |error| <= 40000*64+32 (Q6), so all intermediate sums fit in int32_t. */
        int32_t error = (demand - v->speed)*64 - v->residual;
        int32_t trim = v->trim;
        if (error >= -20*64 && error <= 20*64)
            trim = clip32(trim + error/2, 12000*1024);
        int32_t req = demand*256 + error*48 + trim;
        iq = clip32(round_div(req, 1024), 12000);
        if ((req <= 12000*1024 || error < 0) && (req >= -12000*1024 || error > 0))
            v->trim = trim;
    }
#ifdef SHAFT_MULTIRATE
    torque[i] = iq;
    }
    int32_t iq = torque[i];
#endif
    uint16_t angle = (uint16_t)((uint32_t)o->objPositionActualValue * 4u);
#ifdef SHAFT_WAVE4
    if (!shaft_virtual_foc(i,v->ia,v->ib,angle,(int16_t)iq)) {
#else
    mcu_hal_foc_input_t sample = {
        .ia_q15 = (int16_t)v->ia, .ib_q15 = (int16_t)v->ib, .vbus_raw = 2048,
        .iq_ref_q15 = (int16_t)iq, .enable_outputs = true,
        .angle_step_u16 = (uint16_t)(angle - v->foc.elec_angle_u16)
    };
    if (mcu_hal_foc_step(&v->foc, &sample) != MCU_HAL_OK || !v->foc.outputs_enabled) {
#endif
        stop(i);
        o->objErrorCode = 0xff01;
        return;
    }
    int32_t u = (int32_t)v->foc.duty_u, b = (int32_t)v->foc.duty_v;
    int32_t neutral = (u + b + (int32_t)v->foc.duty_w)/3;
    v->ia = clip32((3*v->ia + (u-neutral))/4, 14000);
    v->ib = clip32((3*v->ib + (b-neutral))/4, 14000);
    o->objTorqueActualValue = (int16_t)((v->foc.iq_meas_q15 + (v->foc.iq_meas_q15 < 0 ? -6 : 6))/12);
    /* Carry sub-LSB acceleration instead of losing low speeds to truncation. */
    int32_t acc = v->residual + 4*v->foc.iq_meas_q15 - v->speed;
    int32_t increment = round_div(acc, 64);
    v->speed = clip32(v->speed + increment, 20000);
    v->residual = acc - increment*64;
    o->objVelocityActualValue = v->speed;
    v->fraction += v->speed*64 + v->residual;
#if defined(SHAFT_IRQ) && SHAFT_KHZ >= 40
    /* Old residual in [-scale/2,scale/2), delta <= 20000*64+32 < scale. */
    int32_t step = (v->fraction >= POS_SCALE/2) - (v->fraction < -POS_SCALE/2);
#else
    int32_t step = round_div(v->fraction, POS_SCALE);
#endif
#if defined(SHAFT_IRQ) && SHAFT_KHZ >= 40
    /* A single tick moves at most one count. Clamp to the symmetric range
     * without a signed overflow or a 64-bit add on every nonzero step. */
    int32_t at = o->objPositionActualValue;
    if (at == INT32_MIN) at = -INT32_MAX;
    else if ((step > 0 && at != INT32_MAX) || (step < 0 && at != -INT32_MAX))
        at += step;
    o->objPositionActualValue = at;
#else
    if (step || o->objPositionActualValue == INT32_MIN)
        o->objPositionActualValue = limited((int64_t)o->objPositionActualValue + step, INT32_MAX);
#endif
    v->fraction -= step*POS_SCALE;
}

#ifdef SHAFT_MULTIRATE
/* Normal projection for a circle about zero. Bound the intermediate products.
 * Outside the lab workspace or near zero radius, use independent position control. */
#ifdef SHAFT_IRQ
/* d = a*a+b*b <= 2*32767^2. The saturated numerator fits in 51 bits.
 * For d >= 2^21, floor(d/1024)>=2048. Dropping ten bits from both
 * inputs raises the tentative quotient by at most one (q<2000).
 * Test the original product to recover exact truncation toward zero. */
static inline int32_t project_abs(uint64_t m, uint32_t d)
{
    uint32_t q;
    if (m >= (uint64_t)d*2000u) q = 2000;
    else if (d < (1u<<21)) q = (uint32_t)m/d;
    else {
        q = (uint32_t)(m>>10)/(d>>10);
        if ((uint64_t)q*d > m) --q;
    }
    return (int32_t)q;
}

static inline int32_t project_axis(int32_t component, int32_t dot, uint32_t d)
{
    /* Both magnitudes fit in 31 bits. Form one unsigned long product. */
    uint32_t u=(uint32_t)(component<0 ? -component : component)*16u;
    uint32_t v=(uint32_t)(dot<0 ? -dot : dot);
    int32_t q=project_abs((uint64_t)u*v,d);
    return (component ^ dot)<0 ? -q : q;
}
#endif

static void contour(void)
{
    axis_feedback_t *x = &FEEDBACK(0), *y = &FEEDBACK(1);
    int32_t a = pos_cmd[0], b = pos_cmd[1];
    correction[0] = correction[1] = 0;
#ifdef SHAFT_HOST_AB
    if (lab_bypass) return;
#endif
    if (axes[0].mode != 8 || axes[1].mode != 8 ||
        a < -32767 || a > 32767 || b < -32767 || b > 32767) return;
    int32_t norm = a*a + b*b;
    if (norm < 256) return;
    int32_t dot = a*clip32(a-clip32(x->objPositionActualValue,65534),32767) +
                  b*clip32(b-clip32(y->objPositionActualValue,65534),32767);
#ifdef SHAFT_IRQ
    correction[0] = project_axis(a,dot,(uint32_t)norm);
    correction[1] = project_axis(b,dot,(uint32_t)norm);
#else
    correction[0] = limited(INT64_C(16)*a*dot/norm, 2000);
    correction[1] = limited(INT64_C(16)*b*dot/norm, 2000);
#endif
}

#ifdef SHAFT_IRQ
/* ISR owns motion. Only the foreground owns the SSC object dictionary.
 * The timer source is masked for paired handoff, never for SSC/SPI service. */
volatile uint32_t shaft_expirations;
static void trip(void)
{
    armed = false;
    expired = true;
    stop(0);
    stop(1);
}

void shaft_tick(uint32_t raw, bool fault)
{
    if (fault) {
        if (armed) trip();
        else expired = true;
        return;
    }
    if (!armed) return;
    if (raw-stamp >= lifetime) { ++shaft_expirations; trip(); return; }
    /* Both axes use the same sample. Never defer a due update. */
    /* Exactly four position and ten speed instants in one millisecond.
     * A table also avoids two variable-remainder sequences at -O1. */
    static const uint8_t due[SHAFT_KHZ] = {
        [0]=3, [POS_DIV]=1, [2*POS_DIV]=3, [3*POS_DIV]=1,
        [SPEED_DIV]=2, [2*SPEED_DIV]=2, [3*SPEED_DIV]=2, [4*SPEED_DIV]=2,
        [6*SPEED_DIV]=2, [7*SPEED_DIV]=2, [8*SPEED_DIV]=2, [9*SPEED_DIV]=2
    };
    bool pos = due[phase]&1u, speed = due[phase]&2u;
    if (pos) { contour(); ++lab_steps[2]; }
    if (speed) ++lab_steps[1];
    ++lab_steps[0];
    advance(0,pos,speed);
    if (!shadow[0].objErrorCode) advance(1,pos,speed);
    if (shadow[0].objErrorCode || shadow[1].objErrorCode) trip();
    if (++phase == SHAFT_KHZ) phase = 0;
}

#ifndef SHAFT_COMPUTE_ONLY
static void snapshot(void)
{
    for (unsigned i=0;i<2;++i) {
        CiA402Objects *o = &LocalAxes[i].Objects;
        o->objPositionActualValue = shadow[i].objPositionActualValue;
        o->objVelocityActualValue = shadow[i].objVelocityActualValue;
        o->objTorqueActualValue = shadow[i].objTorqueActualValue;
        if (shadow[i].objErrorCode) o->objErrorCode = shadow[i].objErrorCode;
        if (expired) o->objStatusWord &= (uint16_t)~STATUSWORD_DRIVE_FOLLOWS_COMMAND;
    }
}

void lab_schedule(uint32_t now, uint32_t per_ms)
{
    (void)now;
    bool invalid = !per_ms || nAlStatus!=STATE_OP || !bEcatOutputUpdateRunning;
    shaft_lock();
    if (invalid && armed) {
        armed = false;
        expired = true;
        shaft_unlock();
        stop(0);
        stop(1);
        snapshot();
        return;
    }
    snapshot();
    shaft_unlock();
}

/* Only the foreground changes modes and SSC objects. A mode change first
 * disarms the pair. The old plant can then be reset without holding off
 * CCT1. Recheck expiry at publication, including time spent resetting. */
static void publish_pair(void)
{
    bool ready = true, disabled = true, changed = false;
    int8_t modes[2];
    for (unsigned i=0; i<2; ++i) {
        TCiA402Axis *a = &LocalAxes[i];
        CiA402Objects *o = &a->Objects;
        int m = o->objModesOfOperation;
        modes[i] = (nAlStatus==STATE_OP && a->bAxisIsActive &&
            bEcatOutputUpdateRunning && m>=8 && m<=10) ? (int8_t)m : 0;
        o->objModesOfOperationDisplay = modes[i];
        if (modes[i] != axes[i].mode) changed = true;
        if (o->objControlWord) disabled = false;
        if (!modes[i] || !a->bAxisFunctionEnabled || a->i16State!=STATE_OPERATION_ENABLED ||
            (o->objControlWord & 0x8fu)!=15u || a->u16PendingOptionCode || o->objErrorCode)
            ready = false;
    }
    uint32_t age_limit = 36000u; /* T1 12 MHz, 3 ms */
#ifdef MCU_HAL_LAB_SYNC0
    uint32_t ns = sSyncManOutPar.u32Sync0CycleTime;
    if (ns > 10000000u) ns = 10000000u;
    age_limit = (36u*ns+999u)/1000u;
#endif
    shaft_lock();
#ifdef SHAFT_RL40
    /* Catch a gap even when the next PDO arrives just before the ISR.
     * Disarm under the timer lock. Stop both loads outside it below. */
    if (armed && fresh && received - stamp >= lifetime) {
        ++shaft_expirations;
        expired = true;
        armed = false;
    }
#endif
    if (fresh && disabled) expired = false;
    if (shadow[0].objErrorCode || shadow[1].objErrorCode) ready = false;
    if (changed) {
        armed = false;
        shaft_unlock();
        for (unsigned i=0; i<2; ++i) {
            if (ready && fresh && !expired && modes[i]!=axes[i].mode) stop(i);
            axes[i].mode = modes[i];
        }
        shaft_lock();
    }
    if (ready && fresh && shaft_raw()-received >= age_limit) expired = true;
    if (!ready || expired || (changed && !fresh)) {
        armed = false;
        shaft_unlock();
        stop(0);
        stop(1);
        for (unsigned i=0; i<2; ++i)
            LocalAxes[i].Objects.objStatusWord &= (uint16_t)~STATUSWORD_DRIVE_FOLLOWS_COMMAND;
        snapshot();
        return;
    }
    if (fresh) {
        if (!armed) phase = 0;
        for (unsigned i=0; i<2; ++i) {
            pos_cmd[i] = LocalAxes[i].Objects.objTargetPosition;
            vel_cmd[i] = LocalAxes[i].Objects.objTargetVelocity;
            iq_cmd[i] = axes[i].target;
        }
        stamp = received;
        lifetime = age_limit;
        armed = true;
    }
    snapshot();
    shaft_unlock();
}
#endif
#else
void lab_schedule(uint32_t now, uint32_t per_ms)
{
    current = now;
    if (!armed) return;
    uint32_t age = 3u*per_ms; /* three nominal 1 ms FreeRun commands */
#ifdef MCU_HAL_LAB_SYNC0
    /* A short DC period must never inherit the 10 ms fixture's stale window.
     * Round up to the next tick. Cap at 30 ms. Zero period fails closed. */
    uint32_t ns = sSyncManOutPar.u32Sync0CycleTime;
    if (ns > 10000000u) ns = 10000000u;
    if (per_ms && per_ms <= 1000) {
        uint32_t tick_ns = 1000000u/per_ms;
        age = (3u*ns + tick_ns - 1u)/tick_ns;
    }
#endif
    if (!per_ms || per_ms > 1000 || now-stamp >= age ||
        now-last >= age || nAlStatus != STATE_OP || !bEcatOutputUpdateRunning) {
        lab_axes_idle();
        return;
    }
    /* A 2 us timebase cannot represent a 25 us period. Retain the remainder.
     * now-last < 30*1000, rate <= 100, so this accumulator fits in 32 bits. */
    substep += (now-last)*SHAFT_KHZ;
    last = now;
    while (substep >= per_ms) {
        substep -= per_ms;
        if (!phase) { contour(); ++lab_steps[2]; }
        if (!(phase % SPEED_DIV)) ++lab_steps[1];
        ++lab_steps[0];
        advance(0);
        advance(1);
        if (LocalAxes[0].Objects.objErrorCode || LocalAxes[1].Objects.objErrorCode) {
            lab_axes_idle();
            return;
        }
        phase = (phase+1)%POS_DIV;
    }
}
#endif
#endif

#ifndef SHAFT_COMPUTE_ONLY
void APPL_Application(void)
{
    /* Retain sample transition handling, suppress its competing DC motion
     * simulation. Only our fresh SM2 data may advance the virtual load. */
    for (unsigned i = 0; i < 2; ++i) LocalAxes[i].u32CycleTime = 0;
    sample_Application();
#ifdef SHAFT_IRQ
    publish_pair();
    fresh = false;
#else
#ifdef SHAFT_MULTIRATE
    bool ready = true, disabled = true;
#endif
    for (unsigned i = 0; i < 2; ++i) {
        TCiA402Axis *a = &LocalAxes[i];
        CiA402Objects *o = &a->Objects;
        int mode = o->objModesOfOperation;
        if (nAlStatus != STATE_OP || !a->bAxisIsActive || !bEcatOutputUpdateRunning ||
            mode < 8 || mode > 10) mode = 0;
#ifdef SHAFT_MULTIRATE
        if (mode != axes[i].mode) armed = false;
        if (o->objControlWord != 0) disabled = false;
#endif
        if (mode != axes[i].mode) stop(i);
        axes[i].mode = (int8_t)mode;
        o->objModesOfOperationDisplay = (int8_t)mode;
        if (!mode || !a->bAxisFunctionEnabled || a->i16State != STATE_OPERATION_ENABLED ||
            (o->objControlWord & 0x8fu) != 15u || a->u16PendingOptionCode || o->objErrorCode) {
            stop(i);
            o->objStatusWord &= (uint16_t)~STATUSWORD_DRIVE_FOLLOWS_COMMAND;
#ifdef SHAFT_MULTIRATE
            ready = false;
        }
#else
        } else if (fresh) advance(i);
#endif
    }
#ifdef SHAFT_MULTIRATE
    if (fresh && disabled) expired = false;
    if (!ready || expired) {
        armed = false;
        stop(0);
        stop(1);
        for (unsigned i = 0; i < 2; ++i)
            LocalAxes[i].Objects.objStatusWord &= (uint16_t)~STATUSWORD_DRIVE_FOLLOWS_COMMAND;
    } else if (fresh) {
        if (!armed) { phase = 0; substep = 0; last = current; }
        for (unsigned i = 0; i < 2; ++i) {
            pos_cmd[i] = LocalAxes[i].Objects.objTargetPosition;
            vel_cmd[i] = LocalAxes[i].Objects.objTargetVelocity;
            iq_cmd[i] = axes[i].target;
        }
        armed = true;
        stamp = current;
    }
#endif
    fresh = false;
#endif
}
#endif
