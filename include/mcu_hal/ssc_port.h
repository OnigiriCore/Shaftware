#ifndef MCU_HAL_SSC_PORT_H
#define MCU_HAL_SSC_PORT_H

#include "mcu_hal/ethercat.h"

/* Single-owner, polled SSC V5.13 communications port. Supply an already opened
 * stack-neutral LAN9253 PDI and a bound monotonic time source. Never call from
 * an ISR, concurrently, or with the legacy EtherCAT cycle/FSA. The sample's
 * CiA402 FSA has sole ownership; it does not drive a motor or enable PWM.
 *
 * Every stack invocation has one operation deadline, including SSC polling
 * loops whose hardware callback returns void. A callback abort unwinds only to
 * this port's active invocation. SPI backends must themselves be bounded.
 *
 * Any transport/deadline/allocation fault invalidates the PDI and latches the
 * port until reset. No recovery/restart after a partial stack operation is
 * offered. Read-side outputs from a failed invocation are invalid. A source
 * with resolution dividing 1 ms is required. Call service at least every
 * 100 ms; this is a liveness limit, not a real-time servo rate guarantee.
 *
 * Identity defaults are unprovisioned. A deployable image needs authorized
 * VENDOR_ID, PRODUCT_CODE, REVISION_NUMBER, matched ESI and SII configuration.
 */
mcu_hal_status_t mcu_hal_ssc_start(mcu_hal_lan9253_t *esc,
                                   mcu_hal_tick_t operation_timeout_ticks);
mcu_hal_status_t mcu_hal_ssc_service(void);
mcu_hal_status_t mcu_hal_ssc_last_error(void);
uint16_t mcu_hal_ssc_al_state(void);
/* Software inhibit only: no hardware I/O; physical gate control is target-owned. */
void mcu_hal_ssc_halt(void);

#endif
