#include <assert.h>
#include "virtual_axes.c"

TCiA402Axis LocalAxes[2];
static uint32_t now = UINT32_MAX - 2000u;
static bool locked;
void shaft_lock(void) { assert(!locked); locked = true; }
void shaft_unlock(void) { assert(locked); locked = false; }
uint32_t shaft_raw(void) { return now; }
UINT16 sample_GenerateMapping(UINT16 *in, UINT16 *out) { *in = *out = 26; return 0; }
void sample_Application(void) {}

static void command(unsigned control, unsigned mode)
{
    UINT16 data[13] = {0};
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t *p = (uint8_t *)data + 13*i;
        int sign = i ? -1 : 1;
        put(p, control, 2);
        put(p+2, sign*300, 4);
        put(p+6, sign*500, 4);
        put(p+10, sign*80, 2);
        p[12] = mode;
    }
    APPL_OutputMapping(data);
    APPL_Application();
    assert(!locked);
}

int main(void)
{
    sSyncManOutPar.u32Sync0CycleTime = 125000;
    assert(!lab_axes_init());
    for (unsigned i = 0; i < 2; ++i) {
        LocalAxes[i].bAxisIsActive = LocalAxes[i].bAxisFunctionEnabled = true;
        LocalAxes[i].i16State = STATE_OPERATION_ENABLED;
        assert(axes[i].foc.pi_d.kp_q15 == shaft_rl[i][0]);
        assert(axes[i].foc.pi_q.kp_q15 == shaft_rl[i][1]);
        assert(axes[i].foc.pi_d.ki_q15 == shaft_rl[i][2]);
    }
    assert(shaft_rl[0][0] != shaft_rl[1][0]);
    for (int frame = 0; frame < 800; ++frame) {
        command(15, frame < 400 ? 8 : frame < 600 ? 9 : 10);
        assert(armed && lifetime == 4500);
        for (int k = 0; k < 5; ++k) {
            shaft_tick(now, false);
            assert(axes[0].foc.outputs_enabled && axes[1].foc.outputs_enabled);
            now += 300;
        }
        lab_schedule(now, 12000);
        UINT16 data[13];
        APPL_InputMapping(data);
        assert(((uint8_t *)data)[12] == ((uint8_t *)data)[25]);
        if (frame == 399) {
            assert((int32_t)get((uint8_t *)data+2, 4) > 0);
            assert((int32_t)get((uint8_t *)data+15, 4) < 0);
        }
    }
    assert(lab_steps[0] == 4000 && lab_steps[1] == 1000 && lab_steps[2] == 400);
    now = stamp + lifetime - 1;
    shaft_tick(now, false);
    assert(armed);
    shaft_tick(++now, false);
    assert(!armed && expired && shaft_expirations == 1);
    assert(!axes[0].foc.outputs_enabled && !axes[1].foc.outputs_enabled);
    command(15, 8);
    assert(!armed);
    command(0, 8);
    command(15, 8);
    assert(armed);
    /* A fresh PDO cannot mask an inter-frame timeout between ISR calls. */
    now = stamp + lifetime - 1;
    command(15, 8);
    assert(armed && shaft_expirations == 1);
    for (unsigned late = 0; late < 2; ++late) {
        now = stamp + lifetime + late;
        command(15, 8);
        assert(!armed && expired && shaft_expirations == 2+late);
        assert(!axes[0].foc.outputs_enabled && !axes[1].foc.outputs_enabled);
        command(0, 8);
        command(15, 8);
        assert(armed);
    }
    shaft_tick(now, true);
    assert(!armed && expired);
    command(0, 8);
    command(15, 8);
    axes[1].ia = 31000;
    shaft_tick(now, false);
    assert(!armed && shadow[1].objErrorCode && !axes[0].foc.outputs_enabled);
}
