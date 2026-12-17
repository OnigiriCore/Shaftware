/* Fixed two-axis lab profile. External SSC owns ESM, FSA and CoE.
 * No output hardware is linked. One numerical step per consumed SM2 update. */
#include "mcu_hal/foc.h"
#include "ecatslv.h"
#include "ecatappl.h"
#include "applInterface.h"
#include "cia402appl.h"
#include "coeappl.h"
#include <limits.h>

extern TCiA402Axis LocalAxes[MAX_AXES];
extern UINT16 sample_GenerateMapping(UINT16 *, UINT16 *);
extern void sample_Application(void);
_Static_assert(MAX_AXES == 2 && MAX_PD_INPUT_SIZE == 26 && MAX_PD_OUTPUT_SIZE == 26,
               "fixed profile requires two 13-byte PDOs per direction");

typedef struct {
    mcu_hal_foc_t foc;
    int32_t ia, ib, speed, fraction, trim, residual;
    int16_t target;
    int8_t mode;
} lab_axis;
static lab_axis axes[2];
static bool fresh;
static const TSDOINFOENTRYDESC torque_desc = {
    DEFTYPE_INTEGER16, 16, ACCESS_READWRITE | OBJACCESS_RXPDOMAPPING
};
static const UCHAR target_name[] = "Target torque\0\377";
static TOBJECT torque_od[2];

static int32_t limited(int64_t x, int32_t limit)
{
    return x < -limit ? -limit : (x > limit ? limit : (int32_t)x);
}

static void stop(unsigned i)
{
    lab_axis *v = &axes[i];
    CiA402Objects *o = &LocalAxes[i].Objects;
    v->ia = v->ib = v->speed = v->fraction = v->trim = v->residual = 0;
    o->objVelocityActualValue = o->objTorqueActualValue = 0;
    mcu_hal_foc_safe_stop(&v->foc, 0);
}

/* DC may stop calling APPL_Application altogether when Sync0 is lost. */
void lab_axes_idle(void)
{
    fresh = false;
    for (unsigned i = 0; i < 2; ++i) {
        CiA402Objects *o = &LocalAxes[i].Objects;
        stop(i);
        axes[i].mode = 0;
        axes[i].target = 0;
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

/* Ties toward positive infinity give a unique residual in [-d/2, d/2).
 * Rounding both ties away from zero can toggle a stationary position. */
static inline int32_t round_div(int32_t n, int32_t d)
{
    return (n + (n < 0 ? 1 - d/2 : d/2))/d;
}

/* Synthetic wye RL load, normalized torque and viscous inertia. Virtual dt
 * is 1 ms. The actual C current loop sees phase measurements from prior PWM.
 * Position units are counts, one electrical turn is 16384 counts. */
static void advance(unsigned i)
{
    lab_axis *v = &axes[i];
    CiA402Objects *o = &LocalAxes[i].Objects;
    int32_t demand = limited(o->objTargetVelocity, 20000);
    if (v->mode == 8) {
        int64_t dx = ((int64_t)o->objTargetPosition - o->objPositionActualValue)*64000 - v->fraction;
        /* 15 ms position error time constant. Limit before narrowing. */
        demand = limited(dx, 300000*64)/(15*64);
    }
    int32_t iq;
    if (v->mode == 10) {
        iq = limited(v->target, 1000)*12;
    } else {
        /* Known drag needs iq = speed/4. PI correction in Q10, with
         * integral separation outside the trim band and at saturation.
         * |error| <= 40000*64+32 (Q6), so all intermediate sums fit in int32_t. */
        int32_t error = (demand - v->speed)*64 - v->residual;
        int32_t trim = v->trim;
        if (error >= -20*64 && error <= 20*64)
            trim = limited(trim + error/2, 12000*1024);
        int32_t req = demand*256 + error*48 + trim;
        iq = limited(round_div(req, 1024), 12000);
        if ((req <= 12000*1024 || error < 0) && (req >= -12000*1024 || error > 0))
            v->trim = trim;
    }
    uint16_t angle = (uint16_t)((uint32_t)o->objPositionActualValue * 4u);
    mcu_hal_foc_input_t sample = {
        .ia_q15 = (int16_t)v->ia, .ib_q15 = (int16_t)v->ib, .vbus_raw = 2048,
        .iq_ref_q15 = (int16_t)iq, .enable_outputs = true,
        .angle_step_u16 = (uint16_t)(angle - v->foc.elec_angle_u16)
    };
    if (mcu_hal_foc_step(&v->foc, &sample) != MCU_HAL_OK || !v->foc.outputs_enabled) {
        stop(i);
        o->objErrorCode = 0xff01;
        return;
    }
    int32_t u = (int32_t)v->foc.duty_u, b = (int32_t)v->foc.duty_v;
    int32_t neutral = (u + b + (int32_t)v->foc.duty_w)/3;
    v->ia = limited((3*v->ia + (u-neutral))/4, 14000);
    v->ib = limited((3*v->ib + (b-neutral))/4, 14000);
    o->objTorqueActualValue = (int16_t)((v->foc.iq_meas_q15 + (v->foc.iq_meas_q15 < 0 ? -6 : 6))/12);
    /* Carry sub-LSB acceleration instead of losing low speeds to truncation. */
    int32_t acc = v->residual + 4*v->foc.iq_meas_q15 - v->speed;
    int32_t increment = round_div(acc, 64);
    v->speed = limited(v->speed + increment, 20000);
    v->residual = acc - increment*64;
    o->objVelocityActualValue = v->speed;
    v->fraction += v->speed*64 + v->residual;
    int32_t step = round_div(v->fraction, 64000);
    o->objPositionActualValue = limited((int64_t)o->objPositionActualValue + step, INT32_MAX);
    v->fraction -= step*64000;
}

void APPL_Application(void)
{
    /* Retain sample transition handling, suppress its competing DC motion
     * simulation. Only our fresh SM2 data may advance the virtual load. */
    for (unsigned i = 0; i < 2; ++i) LocalAxes[i].u32CycleTime = 0;
    sample_Application();
    for (unsigned i = 0; i < 2; ++i) {
        TCiA402Axis *a = &LocalAxes[i];
        CiA402Objects *o = &a->Objects;
        int mode = o->objModesOfOperation;
        if (nAlStatus != STATE_OP || !a->bAxisIsActive || !bEcatOutputUpdateRunning ||
            mode < 8 || mode > 10) mode = 0;
        if (mode != axes[i].mode) stop(i);
        axes[i].mode = (int8_t)mode;
        o->objModesOfOperationDisplay = (int8_t)mode;
        if (!mode || !a->bAxisFunctionEnabled || a->i16State != STATE_OPERATION_ENABLED ||
            (o->objControlWord & 0x8fu) != 15u || a->u16PendingOptionCode || o->objErrorCode) {
            stop(i);
            o->objStatusWord &= (uint16_t)~STATUSWORD_DRIVE_FOLLOWS_COMMAND;
        } else if (fresh) advance(i);
    }
    fresh = false;
}
