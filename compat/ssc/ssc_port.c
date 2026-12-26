/* MCU_HAL adapter for externally supplied SSC. Contains no SSC implementation. */
#include "mcu_hal/ssc_port.h"
#include "ecatslv.h"
#include "ecatappl.h"
#include "applInterface.h"
#include "cia402appl.h"
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Public symbols supplied by the sample but not declared in its headers. */
extern BOOL bInitFinished;
extern UINT16 CiA402_Init(void);
#ifdef MCU_HAL_VIRTUAL_AXES
extern UINT16 lab_axes_init(void);
extern void lab_axes_idle(void);
#endif

_Static_assert(sizeof(UINT16) == 2u && sizeof(UINT32) == 4u, "SSC scalar widths");
_Static_assert(sizeof(TSYNCMAN) == 8u, "ESC SyncManager register layout");
_Static_assert(sizeof(TCiA402PDO1600) == 12u, "combined RxPDO wire layout");
_Static_assert(sizeof(TCiA402PDO1A00) == 12u, "combined TxPDO wire layout");
_Static_assert(sizeof(TCiA402PDO1601) == 8u, "CSP RxPDO includes padding");
_Static_assert(sizeof(TCiA402PDO1602) == 8u, "CSV RxPDO includes padding");

enum { SMALL_SLOTS = 4, SMALL_BYTES = 512, AXIS_SLOTS = 2, AXIS_BYTES = 3072 };
typedef union { max_align_t align; uint8_t bytes[SMALL_BYTES]; } small_slot_t;
typedef union { max_align_t align; uint8_t bytes[AXIS_BYTES]; } axis_slot_t;
static small_slot_t g_small[SMALL_SLOTS];
static axis_slot_t g_axis[AXIS_SLOTS];
static bool g_small_used[SMALL_SLOTS], g_axis_used[AXIS_SLOTS];
static mcu_hal_lan9253_t *g_esc;
static mcu_hal_deadline_t g_deadline;
static mcu_hal_tick_t g_operation_timeout, g_accounted_ticks;
static uint32_t g_ticks_per_ms;
static mcu_hal_status_t g_error = MCU_HAL_OK;
static bool g_ever_started, g_running, g_guard_active;
static jmp_buf g_abort;

static void fail(mcu_hal_status_t error)
{
    if (g_error == MCU_HAL_OK) g_error = error;
#ifdef SHAFT_MULTIRATE
    if (g_running) lab_axes_idle();
#endif
    g_running = false;
    bInitFinished = FALSE;
    if (g_esc != NULL) {
        g_esc->initialized = false;
        g_esc->legacy_esm_owner = false;
        g_esc->wdt_ok = false;
    }
    if (g_guard_active) longjmp(g_abort, 1);
}

static bool check_operation(void)
{
    bool expired = false;
    mcu_hal_status_t status;
    if (!g_guard_active || g_error != MCU_HAL_OK || g_esc == NULL) {
        fail(g_error == MCU_HAL_OK ? MCU_HAL_ESTATE : g_error);
        return false;
    }
    status = mcu_hal_deadline_expired(&g_deadline, &expired);
    if (status != MCU_HAL_OK || expired) {
        fail(status == MCU_HAL_OK ? MCU_HAL_ETIMEOUT : status);
        return false;
    }
    return true;
}

void *mcu_hal_ssc_alloc(size_t size)
{
    unsigned i;
    if (!check_operation()) return NULL;
    if (size != 0u && size <= SMALL_BYTES) {
        for (i = 0; i < SMALL_SLOTS; ++i) {
            if (!g_small_used[i]) {
                g_small_used[i] = true;
                memset(g_small[i].bytes, 0, SMALL_BYTES);
                return g_small[i].bytes;
            }
        }
    } else if (size != 0u && size <= AXIS_BYTES) {
        for (i = 0; i < AXIS_SLOTS; ++i) {
            if (!g_axis_used[i]) {
                g_axis_used[i] = true;
                memset(g_axis[i].bytes, 0, AXIS_BYTES);
                return g_axis[i].bytes;
            }
        }
    }
    fail(MCU_HAL_ERANGE);
    return NULL;
}

void mcu_hal_ssc_free(void *ptr)
{
    unsigned i;
    if (ptr == NULL) return;
    if (!check_operation()) return;
    for (i = 0; i < SMALL_SLOTS; ++i) {
        if (ptr == g_small[i].bytes && g_small_used[i]) {
            g_small_used[i] = false;
            return;
        }
    }
    for (i = 0; i < AXIS_SLOTS; ++i) {
        if (ptr == g_axis[i].bytes && g_axis_used[i]) {
            g_axis_used[i] = false;
            return;
        }
    }
    fail(MCU_HAL_ESTATE);
}

static mcu_hal_tick_t cap_pdi_budget(void)
{
    mcu_hal_tick_t now, elapsed, remaining, configured = g_esc->csr_timeout_ticks;
    if (mcu_hal_time_now(&now) != MCU_HAL_OK) {
        fail(MCU_HAL_ESTATE);
        return configured;
    }
    elapsed = mcu_hal_elapsed(now, g_deadline.start);
    if (elapsed >= g_deadline.timeout) {
        fail(MCU_HAL_ETIMEOUT);
        return configured;
    }
    remaining = g_deadline.timeout - elapsed;
    if (g_esc->csr_timeout_ticks > remaining) g_esc->csr_timeout_ticks = remaining;
    return configured;
}

void HW_EscRead(void *data, uint16_t address, uint16_t length)
{
    mcu_hal_status_t status;
    mcu_hal_tick_t configured;
    if (!check_operation()) return;
    configured = cap_pdi_budget();
    status = mcu_hal_lan9253_pdi_read(g_esc, address, data, length);
    g_esc->csr_timeout_ticks = configured;
    if (status != MCU_HAL_OK) fail(status);
    (void)check_operation();
}

void HW_EscWrite(const void *data, uint16_t address, uint16_t length)
{
    mcu_hal_status_t status;
    mcu_hal_tick_t configured;
    if (!check_operation()) return;
    configured = cap_pdi_budget();
    status = mcu_hal_lan9253_pdi_write(g_esc, address, data, length);
    g_esc->csr_timeout_ticks = configured;
    if (status != MCU_HAL_OK) fail(status);
    (void)check_operation();
}

uint16_t HW_GetALEventRegister(void)
{
    uint8_t bytes[2] = {0, 0};
    HW_EscRead(bytes, 0x0220u, 2u);
    return (uint16_t)(bytes[0] | (uint16_t)bytes[1] << 8);
}

uint32_t HW_GetTimer(void)
{
    mcu_hal_tick_t now;
    uint64_t us;
    if (!check_operation()) return 0;
    if (mcu_hal_time_now(&now) != MCU_HAL_OK) {
        fail(MCU_HAL_ESTATE);
        return 0;
    }
    us = (uint64_t)mcu_hal_elapsed(now, g_accounted_ticks) *
         mcu_hal_time_resolution_us();
    return us > UINT32_MAX ? UINT32_MAX : (uint32_t)us;
}

void HW_ClearTimer(void)
{
    /* Preserve elapsed time and the fractional millisecond, including wrap. */
    if (check_operation()) g_accounted_ticks += g_ticks_per_ms;
}

uint8_t HW_Init(void)
{
    return (uint8_t)(g_esc == NULL || g_error != MCU_HAL_OK);
}

void HW_Release(void)
{
    mcu_hal_ssc_halt();
}

mcu_hal_status_t mcu_hal_ssc_start(mcu_hal_lan9253_t *esc,
                                   mcu_hal_tick_t operation_timeout_ticks)
{
    uint32_t resolution = mcu_hal_time_resolution_us();
    if (g_ever_started || g_guard_active) return MCU_HAL_EBUSY;
    if (g_error != MCU_HAL_OK) return g_error;
    if (esc == NULL || !esc->initialized || esc->legacy_esm_owner ||
        !mcu_hal_timeout_is_valid(operation_timeout_ticks)) return MCU_HAL_EINVAL;
    if (resolution == 0u || resolution > 1000u || 1000u % resolution != 0u)
        return MCU_HAL_EINVAL;
    if (mcu_hal_time_now(&g_accounted_ticks) != MCU_HAL_OK) return MCU_HAL_ESTATE;
    g_esc = esc;
    g_ticks_per_ms = 1000u / resolution;
    g_operation_timeout = operation_timeout_ticks;
    g_ever_started = true;
    if (setjmp(g_abort) != 0) {
        g_guard_active = false;
        return g_error;
    }
    g_guard_active = true;
    if (mcu_hal_deadline_start(&g_deadline, g_operation_timeout) != MCU_HAL_OK)
        fail(MCU_HAL_ESTATE);
#ifdef MCU_HAL_VIRTUAL_AXES
    uint8_t config = 0;
    HW_EscRead(&config, 0x141, 1);
    if (config & 1u) fail(MCU_HAL_ENOTSUP);
    HW_EscRead(&config, 0x151, 1);
#ifdef MCU_HAL_LAB_SYNC0
    if ((config & 0xfcu) != 0x0cu) fail(MCU_HAL_ENOTSUP);
    uint8_t pulse[2];
    HW_EscRead(pulse, 0x982, 2);
    if (pulse[0] || pulse[1]) fail(MCU_HAL_ENOTSUP);
#else
    if (config) fail(MCU_HAL_ENOTSUP);
#endif
#endif
    if (MainInit() != 0u || CiA402_Init() != 0u) fail(MCU_HAL_EIO);
    (void)check_operation();
#ifdef MCU_HAL_VIRTUAL_AXES
    if (lab_axes_init()) fail(MCU_HAL_EIO);
    (void)check_operation();
#endif
    /* Initialization's system-time calibration must not consume service time. */
    if (mcu_hal_time_now(&g_accounted_ticks) != MCU_HAL_OK) fail(MCU_HAL_ESTATE);
    g_running = true;
    g_guard_active = false;
    return MCU_HAL_OK;
}

mcu_hal_status_t mcu_hal_ssc_service(void)
{
    mcu_hal_tick_t now, elapsed;
#ifdef MCU_HAL_VIRTUAL_AXES
    bool was_op = g_running && nAlStatus == STATE_OP;
#endif
    if (g_guard_active) return MCU_HAL_EBUSY;
    if (g_error != MCU_HAL_OK) return g_error;
    if (!g_running) return MCU_HAL_ESTATE;
    if (setjmp(g_abort) != 0) {
        g_guard_active = false;
        return g_error;
    }
    g_guard_active = true;
    if (mcu_hal_deadline_start(&g_deadline, g_operation_timeout) != MCU_HAL_OK ||
        mcu_hal_time_now(&now) != MCU_HAL_OK) fail(MCU_HAL_ESTATE);
#ifdef SHAFT_MULTIRATE
    extern void lab_schedule(uint32_t, uint32_t);
    lab_schedule(now, g_ticks_per_ms);
#endif
    elapsed = mcu_hal_elapsed(now, g_accounted_ticks);
    if (elapsed > 100u * g_ticks_per_ms) fail(MCU_HAL_ETIMEOUT);
    /* These iterations account for real elapsed milliseconds, not loop time. */
    while (elapsed >= g_ticks_per_ms) {
        (void)check_operation();
        ECAT_CheckTimer();
        g_accounted_ticks += g_ticks_per_ms;
        elapsed -= g_ticks_per_ms;
    }
#ifdef MCU_HAL_LAB_SYNC0
    if (bEscIntEnabled && (HW_GetALEventRegister() &
        (PROCESS_OUTPUT_EVENT | PROCESS_INPUT_EVENT | SYNC0_EVENT))) PDI_Isr();
#endif
    MainLoop();
#ifdef MCU_HAL_VIRTUAL_AXES
    if (was_op && (!bEcatOutputUpdateRunning || nAlStatus != STATE_OP)) lab_axes_idle();
#endif
    (void)check_operation();
    g_guard_active = false;
    return MCU_HAL_OK;
}

mcu_hal_status_t mcu_hal_ssc_last_error(void)
{
    return g_error;
}

uint16_t mcu_hal_ssc_al_state(void)
{
    return g_running && g_error == MCU_HAL_OK ? nAlStatus : 0u;
}

void mcu_hal_ssc_halt(void)
{
    fail(MCU_HAL_ESTATE);
}
