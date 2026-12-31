/* Portable computational link probe. No SSC, transport, clocks, peripherals
 * or drive outputs. The exact same tick, feedback update and FOC run on host. */
#define SHAFT_COMPUTE_ONLY 1
#define SHAFT_RL40 1
#define SHAFT_MULTIRATE 1
#define SHAFT_IRQ 1
#define SHAFT_KHZ 40
#define SHAFT_TUNED_CSP 1
#include "virtual_axes.c"

volatile int32_t shaft_probe_position[2];

int main(void)
{
    uint32_t raw = UINT32_MAX - 600;
    for (unsigned i = 0; i < 2; ++i) {
        if (mcu_hal_foc_init(&axes[i].foc, 60400, 80, 0, 0) != MCU_HAL_OK) return 1;
        set_rl40_gains(i);
        axes[i].mode = 8;
        pos_cmd[i] = i ? -300 : 300;
    }
    lifetime = 4500;
    armed = true;
    for (unsigned frame = 0; frame < 800; ++frame) {
        stamp = raw;
        for (unsigned k = 0; k < 5; ++k) {
            shaft_tick(raw, false);
            raw += 300;
        }
    }
    for (unsigned i = 0; i < 2; ++i)
        shaft_probe_position[i] = shadow[i].objPositionActualValue;
    if (!armed || lab_steps[0] != 4000 || lab_steps[1] != 1000 || lab_steps[2] != 400)
        return 2;
    if (shaft_probe_position[0] <= 0 || shaft_probe_position[1] >= 0) return 3;
    shaft_tick(stamp + lifetime, false);
    return armed || !expired || axes[0].foc.outputs_enabled || axes[1].foc.outputs_enabled;
}
